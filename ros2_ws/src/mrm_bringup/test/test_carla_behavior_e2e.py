"""End-to-end integration test for the CONTEXT/ODD-aware MRM behavior loop over
a REAL CARLA physics sim (the M4/behavior-milestone capstone).

Where the M3 capstone (test_carla_e2e.py) proved a LiDAR loss brakes the ego to
a stop wherever it is (blanket PROMPT_STOP), this test proves the behavior layer
added in Tasks 1-7 does something SMARTER with the same fault, and that the
independent AEB channel (Task 3/6) has the final say on `/cmd`:

  * Scenario `junction_clear`: inject the LiDAR DROP while the ego is INSIDE a
    junction and still moving. The behavior_selector fuses `/ads_mode` +
    `/odd_context` and picks CLEAR_CONFLICT_ZONE (not PROMPT_STOP), so the ego
    keeps rolling through the conflict zone under the brake-only override rather
    than slamming to an immediate halt inside the intersection, and only settles
    into terminal MRC once it has coasted to a stop.

  * Scenario `aeb_in_junction`: park a stationary vehicle in the junction ahead,
    then inject the SAME fault on approach so the behavior layer again selects a
    MOTION maneuver (CLEAR_CONFLICT_ZONE -> arbiter commands `/cmd_planned` > 0).
    The independent forward obstacle sensor trips `/collision_risk`, and the
    aeb_guard hard-brakes `/cmd` to 0 -- the ego stops SHORT of the junction
    (never enters it) even though the planner is still commanding motion. The
    coincident `/cmd_planned` > 0 while `/cmd` == 0 is the proof that the AEB
    GATE, not the planner, brought the ego to rest.

Why brake-only physics shapes the assertions (see the bridge's `_decide_and_apply`
throttle=0 invariant): during any MRM/MRC override the bridge NEVER applies
throttle, so CLEAR_CONFLICT_ZONE cannot MAINTAIN its 4 m/s target -- it can only
let momentum carry the ego forward while it coasts down. In Town10's large
junctions the ego therefore reliably coasts to a stop *within* the junction. So
`junction_clear` asserts the reproducible, physically-honest facts (CLEAR chosen
NOT PROMPT_STOP; ego observed in-junction and MOVING after MRM; eventual MRC) and
deliberately does NOT assert "fully exits the junction before stopping" -- that
outcome depends on actuator/geometry physics the design explicitly forbids
(a safety maneuver may never accelerate), not on the behavior policy under test.
The pure `MRM + in/near junction => CLEAR_CONFLICT_ZONE` rule is covered
exhaustively and deterministically by mrm_behavior's unit tests; this e2e proves
the same decision survives the full real-sim loop.

Pipeline lifecycle (why each scenario launches its OWN pipeline): the mode FSM
COMMITS on MRM and LATCHES terminal MRC once the ego stops -- it never recovers
to NOMINAL. A single pipeline bringup can therefore serve exactly ONE
injection/MRM/MRC cycle; a second scenario would find the graph already pinned in
MRC. So rather than the launch_testing-managed single bringup that M3 used, each
scenario method here brings up `pipeline_behavior.launch.py` in its OWN process
group via `ros2 launch` and tears it down with a SIGINT to that group (never
kill -9), so the two scenarios run against two independent, fresh pipelines from
a single test file / single add_launch_test entry.

Determinism / robustness (same discipline as test_carla_e2e.py):
  - CARLA-down => SKIP cleanly (TCP probe) and launch NOTHING, so a full colcon
    test stays 0-failures where no server runs; CARLA-up => RUN + PASS.
  - No fixed sleeps: poll for a STABLE NOMINAL precondition, then gate injection
    on real sim geometry/progress (ego in/approaching a junction while moving and
    LiDAR flowing), not wallclock. A pre-injection MRM/MRC fails fast (guards the
    consumer-chain startup ordering).
  - CARLA is ALWAYS restored to async in teardown (best-effort, direct carla
    API) and every spawned obstacle destroyed, so a failing run can never leave
    the shared server sync-wedged or littered with actors for the next one.
"""
import os
import signal
import socket
import subprocess
import time
import unittest

import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy
from geometry_msgs.msg import Twist
from mrm_msgs.msg import AdsMode, CollisionRisk, InjectCmd, MrmManeuver, OddContext
from rclpy.node import Node
from std_msgs.msg import Float32

# --- CARLA endpoint (a server is expected to already be up + healthy) --------
CARLA_HOST = '127.0.0.1'
CARLA_PORT = 2000

# --- Pipeline bringup --------------------------------------------------------
# Command that brings up the full behavior pipeline against the real bridge.
_PIPELINE_LAUNCH = ['ros2', 'launch', 'mrm_bringup', 'pipeline_behavior.launch.py']

# The consumer chain sits behind an 8 s TimerAction while the bridge connects,
# spawns the ego and starts streaming; 60 s leaves ample headroom over CARLA
# spawn jitter for cross-process DDS discovery of /ads_mode + /inject.
_DISCOVERY_TIMEOUT_S = 60.0

# Poll budget for the stable NOMINAL + moving + lidar-flowing precondition once
# the graph is discovered.
_NOMINAL_PRECONDITION_TIMEOUT_S = 30.0

# NOMINAL must hold across this many consecutive /ads_mode samples before we
# trust it (rejects a transient first reading); ~3 samples @ 20 Hz.
_CONSEC_NOMINAL_REQUIRED = 3

# Minimum /carla/ego_speed samples received before injecting: ties the trigger
# to real sim progress (the bridge publishes ego speed every fixed-delta tick),
# not wallclock. We deliberately gate on ego_speed rather than subscribing to
# /carla/lidar: that point cloud is ~2 MB @ 20 Hz, and a test-side subscriber to
# it during the pipeline's fragile 8 s consumer-startup window adds enough DDS /
# bandwidth load to slow the fault_injector -> monitor lidar path into a startup
# SENSOR-LOST false-trip (the known limitation the pipeline docstring flags). The
# tiny ego_speed stream proves the bridge is ticking without that side effect.
_MIN_SPEED_SAMPLES_BEFORE_INJECT = 20

# How many times to relaunch the pipeline if it false-trips to MRM/MRC during
# startup before we ever inject. The fixed 8 s consumer-start timer is a known-
# fragile gate (see pipeline_behavior.launch.py): when the shared server was just
# cycled by a prior scenario's teardown, the bridge's reconnect+spawn+stream can
# slip past the 8 s mark and the monitor false-trips SENSOR-LOST on the first
# missing /lidar. That is a transient bring-up race, not a behavior-policy
# failure, so we bring a fresh pipeline up (after a quiesce) rather than fail.
_MAX_LAUNCH_ATTEMPTS = 6

# Seconds to let the CARLA server quiesce (after the async restore + previous
# actors are gone) before a fresh bridge connects, so its spawn+stream completes
# well within the pipeline's 8 s consumer-start window. Cheap insurance that
# markedly cuts the startup-false-trip rate versus relaunching immediately.
_SERVER_QUIESCE_S = 4.0

# The ego must be moving at least this fast (m/s) at injection so the maneuver
# has real momentum to act on. Autopilot cruises ~8 m/s and slows to ~5 m/s as it
# accelerates away from the give-way stop into each junction, so 4.0 comfortably
# catches the deterministic route's junctions while guaranteeing genuine motion.
# Used by both scenarios' injection gates.
_INJECT_SPEED_GATE_MPS = 4.0

# Poll budget for the ego to reach the junction geometry each scenario needs
# (in-junction-while-moving for junction_clear; approaching-a-junction for aeb).
# The deterministic seed-0 route hits its first usable junction well within this.
_JUNCTION_SEARCH_TIMEOUT_S = 50.0

# Deadline from injection within which /ads_mode must reach MRM.
_POST_INJECT_MRM_DEADLINE_S = 10.0

# Window (from injection) to observe the maneuver, the through-junction motion
# and the eventual MRC latch. junction_clear coasts to a stop in ~10 s under the
# brake-only override; 30 s tolerates a much slower decel / MRC latency.
_POST_INJECT_OBSERVE_S = 30.0

# --- junction_clear thresholds ----------------------------------------------
# Speed (m/s) above which the ego counts as "genuinely moving in the conflict
# zone" at the moment it is first seen in-junction after MRM.
_EGO_MOVING_MPS = 1.0
# Speed (m/s) above which a post-MRM in-junction sample counts as "still
# moving" (looser than _EGO_MOVING_MPS; the point is it did not dead-stop).
_MOVING_EPS_MPS = 0.2
# Minimum number of post-MRM in-junction samples that must show the ego still
# moving -- proves sustained motion through the zone, not a one-frame blip.
_MIN_MOVING_IN_JUNCTION_SAMPLES = 3

# --- aeb_in_junction thresholds ---------------------------------------------
# Injection gate: ego approaching a junction (not yet in it) within this many
# metres, so the behavior layer selects a motion maneuver (dist < 8 m margin =>
# CLEAR_CONFLICT_ZONE) as the ego closes on the parked obstacle.
_AEB_APPROACH_DIST_MAX_M = 9.0
# Where to park the obstacle: this many metres beyond the junction entrance,
# i.e. inside the junction and in the ego's lane, so it is within the forward
# obstacle sensor's range as the ego approaches.
_AEB_OBSTACLE_AHEAD_EXTRA_M = 3.0
# /cmd_planned.linear.x above this counts as "the planner is commanding motion".
_AEB_CMD_MOTION_MIN_MPS = 0.5
# /cmd.linear.x at/below this counts as "aeb_guard has hard-braked to a stop".
_AEB_CMD_BRAKE_MAX_MPS = 0.1
# Max time gap (s) for a /cmd_planned and /cmd sample to count as coincident
# (both stream at ~20 Hz).
_AEB_COINCIDENCE_S = 0.15

# Speed (m/s) at/below which we consider the ego physically stopped.
_EPS_STOP_MPS = 0.2

# --- receding_vehicle_no_brake thresholds -----------------------------------
# The lead vehicle is spawned this far ahead of the ego (m): well inside the
# 30 m obstacle-sensor range yet clear of a spawn collision with the moving ego.
_RECEDE_SPAWN_AHEAD_M = 12.0
# Sustained forward speed (m/s) re-asserted on the lead every observe iteration
# via set_target_velocity, so it durably outruns the autopilot ego (~8 m/s) and
# the projected closing speed stays firmly negative (receding) for the whole
# window -- far more deterministic than TM autopilot, which only pulls away
# weakly and lets the ego catch back up.
_RECEDE_TARGET_SPEED_MPS = 16.0
# Observation window (s) over which the lead is held receding and /cmd watched.
_RECEDE_OBSERVE_S = 6.0
# Minimum receding-VEHICLE /collision_risk samples required before the "AEB never
# braked" claim is trusted (proves a genuinely observed receding lead, not a
# one-frame blip). ~0.75 s of a 20 Hz stream.
_RECEDE_MIN_RECEDING_SAMPLES = 15
# A /collision_risk sample counts as "receding" when its projected closing speed
# is at/below this (m/s): 0.0 is the exact direction boundary the AEB reflex
# gates on (approaching == closing_speed_mps > 0).
_RECEDE_CLOSING_MAX_MPS = 0.0
# ...and at least one receding sample must be this negative (m/s) to prove the
# lead is genuinely pulling away, not merely pacing the ego at ~0 closing.
_RECEDE_GENUINE_CLOSING_MPS = -1.0

# --- vru_approaching_earlier_brake thresholds --------------------------------
# The walker is spawned this far ahead (m): far enough that the ego first sees it
# while TTC is still in the VRU-only brake band (below), close enough to stay in
# the sensor's forward cone through the approach.
_VRU_SPAWN_AHEAD_M = 18.0
# Observation window (s) covering the approach (the autopilot ego brakes for the
# walker on its own, so closing decays; the VRU-only band is early in this).
_VRU_OBSERVE_S = 5.0
# Minimum VRU /collision_risk samples required to trust the classification.
_VRU_MIN_SAMPLES = 10

# Per-class AEB thresholds MIRRORED from config/aeb.yaml (aeb_guard section) --
# named constants (not magic numbers) so the "VRU brakes earlier than a vehicle
# would" assertion can pin a sample to the band where a VRU trips but a VEHICLE
# does not. MUST stay in sync with config/aeb.yaml.
_TTC_VEHICLE_S = 1.5
_TTC_VRU_S = 3.0
_MIN_DIST_VEHICLE_M = 3.0
_MIN_DIST_VRU_M = 8.0
# /cmd_planned above this counts as "the planner is commanding motion"; a /cmd
# above this counts as "the planner's motion command passed the AEB gate unbraked".
_CMD_MOTION_MIN_MPS = 0.5

_MODE_NAME = {
    AdsMode.NOMINAL: 'NOMINAL', AdsMode.DEGRADED: 'DEGRADED', AdsMode.MRM: 'MRM',
    AdsMode.MRC: 'MRC', AdsMode.RECOVERY: 'RECOVERY',
}
_FC_NAME = {AdsMode.FC_NONE: 'FC_NONE', AdsMode.FC_SENSOR: 'FC_SENSOR',
            AdsMode.FC_COMMS: 'FC_COMMS'}
_MAN_NAME = {
    MrmManeuver.NONE: 'NONE', MrmManeuver.PROMPT_STOP: 'PROMPT_STOP',
    MrmManeuver.DEFERRED_TO_SAFE_POINT: 'DEFERRED_TO_SAFE_POINT',
    MrmManeuver.CLEAR_CONFLICT_ZONE: 'CLEAR_CONFLICT_ZONE',
    MrmManeuver.EMERGENCY_STOP: 'EMERGENCY_STOP',
    MrmManeuver.LIMP_TO_SAFE_EXIT: 'LIMP_TO_SAFE_EXIT',
    MrmManeuver.CREEP_TO_SHOULDER_EDGE: 'CREEP_TO_SHOULDER_EDGE',
    MrmManeuver.REDUCED_SPEED_CONTINUE: 'REDUCED_SPEED_CONTINUE',
}


class _PrematureTrip(Exception):
    """Raised when the pipeline leaves NOMINAL for MRM/MRC on its own, before the
    scenario has injected its fault -- a transient consumer-start / lidar-delivery
    race, retryable by relaunching a fresh pipeline (see bring_up_and_reach_injection)."""


def _carla_up(host: str = CARLA_HOST, port: int = CARLA_PORT, timeout: float = 2.0) -> bool:
    """Return True iff the CARLA RPC port accepts a TCP connection.

    A pure socket probe (no `import carla`) so the SKIP decision is independent
    of whether the client egg is importable.
    """
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def _restore_carla_async(host: str = CARLA_HOST, port: int = CARLA_PORT) -> None:
    """Best-effort: force the CARLA world back to asynchronous mode and destroy
    any leftover ego/obstacle vehicles from a crashed prior run.

    Used both as a preflight (un-wedge a prior sync-crashed run before a fresh
    bridge takes the world into sync mode, and clear a stranded obstacle that
    could block spawns or trip a later run's sensor) and in teardown. Every
    failure is swallowed -- this is a safety net, never a reason to fail.
    """
    try:
        import carla
        client = carla.Client(host, port)
        client.set_timeout(5.0)
        world = client.get_world()
        settings = world.get_settings()
        if settings.synchronous_mode:
            settings.synchronous_mode = False
            world.apply_settings(settings)
        for actor in world.get_actors().filter('vehicle.*'):
            if actor.attributes.get('role_name') in ('ego', 'obstacle'):
                try:
                    actor.destroy()
                except Exception:  # noqa: BLE001 - best-effort cleanup
                    pass
        # This test world spawns no legitimate pedestrians, so any walker is a
        # stray from a crashed VRU-scenario run: sweep it too so a frozen walker
        # left in a lane cannot trip the next run's forward obstacle sensor.
        for actor in world.get_actors().filter('walker.*'):
            try:
                actor.destroy()
            except Exception:  # noqa: BLE001 - best-effort cleanup
                pass
    except Exception:  # noqa: BLE001 - best-effort safety net
        pass


# Probe CARLA ONCE at import time and reuse the result for BOTH the launch
# decision (generate_test_description) and the skip decision (@skipUnless), so
# the two never disagree.
_CARLA_UP = _carla_up()

# Minimal keepalive "process under test". generate_test_description itself
# launches no pipeline (each scenario manages its own -- see the module
# docstring), but launch_testing tears the run down as soon as its managed
# processes exit; with none, it would stop BEFORE the (long) active tests finish
# ("Processes under test stopped before tests completed"). This sleeper keeps the
# launch service alive for the duration and exits 0 on the shutdown SIGINT/SIGTERM
# so the post-shutdown assertExitCodes passes cleanly.
_KEEPALIVE_SRC = (
    'import signal, sys, time\n'
    'signal.signal(signal.SIGINT, lambda *a: sys.exit(0))\n'
    'signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))\n'
    'while True: time.sleep(3600)\n'
)


def generate_test_description():
    """Launch only a keepalive (each scenario method brings up its own pipeline;
    see the module docstring on MRC being terminal). Preflight the async reset
    when the server is up so a poisoned prior run can't wedge us."""
    if _CARLA_UP:
        _restore_carla_async()
    keepalive = launch.actions.ExecuteProcess(
        cmd=['python3', '-u', '-c', _KEEPALIVE_SRC], name='behavior_e2e_keepalive',
        output='log')
    return launch.LaunchDescription([keepalive, launch_testing.actions.ReadyToTest()])


@unittest.skipUnless(
    _CARLA_UP, f'CARLA server not reachable on {CARLA_HOST}:{CARLA_PORT}')
class TestCarlaBehaviorE2E(unittest.TestCase):
    """Two scenarios, each against its own freshly-launched behavior pipeline."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = Node('carla_behavior_e2e_test')
        self.proc = None            # the ros2 launch subprocess (own process group)
        self.obstacle = None        # carla actor spawned by aeb scenario, if any
        self._carla_client = None   # lazily-created client for obstacle spawning

        # (wall_time, mode, fault_class) for every /ads_mode message.
        self.mode_samples = []
        self.node.create_subscription(
            AdsMode, '/ads_mode',
            lambda m: self.mode_samples.append((time.time(), m.mode, m.fault_class)), 20)
        # (wall_time, maneuver) for every /mrm_maneuver message.
        self.maneuver_samples = []
        self.node.create_subscription(
            MrmManeuver, '/mrm_maneuver',
            lambda m: self.maneuver_samples.append((time.time(), m.maneuver)), 20)
        # (wall_time, in_junction, dist_to_junction_m) for every /odd_context.
        self.odd_samples = []
        self.node.create_subscription(
            OddContext, '/odd_context',
            lambda m: self.odd_samples.append(
                (time.time(), m.in_junction, m.dist_to_junction_m)), 20)
        # (wall_time, speed) for every /carla/ego_speed message.
        self.speed_samples = []
        self.node.create_subscription(
            Float32, '/carla/ego_speed',
            lambda m: self.speed_samples.append((time.time(), m.data)), 20)
        # Per /collision_risk message: (wall_time, obstacle_present, obstacle_class,
        # closing_speed_mps, distance_m, ttc_s). The obstacle-class scenarios read
        # the class/closing/geometry fields; the junction AEB scenario reads only
        # (t, present) via *_ unpacking.
        self.risk_samples = []
        self.node.create_subscription(
            CollisionRisk, '/collision_risk',
            lambda m: self.risk_samples.append(
                (time.time(), m.obstacle_present, m.obstacle_class,
                 m.closing_speed_mps, m.distance_m, m.ttc_s)), 20)
        # (wall_time, v) for /cmd_planned (arbiter output) and /cmd (aeb output).
        self.planned_samples = []
        self.node.create_subscription(
            Twist, '/cmd_planned',
            lambda m: self.planned_samples.append((time.time(), m.linear.x)), 20)
        self.cmd_samples = []
        self.node.create_subscription(
            Twist, '/cmd', lambda m: self.cmd_samples.append((time.time(), m.linear.x)), 20)
        self.inject_pub = self.node.create_publisher(InjectCmd, '/inject', 10)

    def _reset_samples(self):
        """Drop all buffered samples -- called before each pipeline (re)launch so a
        prior attempt's MRM/MRC trail can't be mistaken for the fresh graph's."""
        for buf in (self.mode_samples, self.maneuver_samples, self.odd_samples,
                    self.speed_samples, self.risk_samples, self.planned_samples,
                    self.cmd_samples):
            buf.clear()

    def _clear_obstacle(self):
        """Destroy any obstacle left by a prior (retried) attempt so it can't block
        a fresh spawn or trip the next run's collision sensor."""
        if self.obstacle is not None:
            try:
                self.obstacle.destroy()
            except Exception:  # noqa: BLE001 - best-effort cleanup
                pass
            self.obstacle = None

    def tearDown(self):
        # Order matters: tear the pipeline down first (SIGINT lets the bridge's
        # own finally brake + restore async + destroy the ego), then belt-and-
        # suspenders our own obstacle + async restore, then the ROS node.
        self._teardown_pipeline()
        if self.obstacle is not None:
            try:
                self.obstacle.destroy()
            except Exception:  # noqa: BLE001 - best-effort cleanup
                pass
            self.obstacle = None
        _restore_carla_async()
        self.node.destroy_node()

    # -- pipeline process lifecycle --------------------------------------

    def bring_up_and_reach_injection(self, drive_to_injection):
        """Bring up pipeline_behavior, settle it into NOMINAL, then run the
        scenario's `drive_to_injection` callback (which drives the ego to its
        injection gate and injects), and return that callback's result.

        The ENTIRE pre-injection phase is retried (up to _MAX_LAUNCH_ATTEMPTS) on
        any transient MRM/MRC false-trip -- whether at startup (from
        _establish_nominal) or mid-run during the search (the callback raises
        _PrematureTrip). Both are the same known consumer-start / lidar-delivery
        race (see the module docstring), not a behavior-policy failure, so a fresh
        bring-up after a server quiesce is the right response rather than a
        spurious test failure. Once the callback injects, retrying stops -- MRM is
        then EXPECTED and the scenario assertions take over."""
        last_reason = 'no attempt made'
        for attempt in range(1, _MAX_LAUNCH_ATTEMPTS + 1):
            # Guard against a mid-suite CARLA server segfault (a known CARLA
            # instability): without this, every remaining attempt would burn the
            # full discovery timeout waiting for a bridge that can never connect,
            # blowing the ctest timeout with a "no result file" error. A dead
            # server never self-heals, so probe (twice, to ride out a blip) and
            # fail FAST + CLEAR -- the brief's documented "restart CARLA + re-run"
            # response -- instead of hanging.
            if not _carla_up():
                time.sleep(2.0)
                if not _carla_up():
                    self.fail(
                        f'CARLA became unreachable at {CARLA_HOST}:{CARLA_PORT} mid-test '
                        f'(likely a server segfault) after {attempt - 1} clean bring-up(s); '
                        f'restart the carla container and re-run')
            self._reset_samples()
            self._clear_obstacle()
            self._launch_pipeline()
            if not self._wait_for_discovery():
                last_reason = (f'graph did not discover within {_DISCOVERY_TIMEOUT_S}s '
                               f'(no /inject subscriber / /ads_mode publisher)')
                self._teardown_pipeline()
                continue
            ok, reason = self._establish_nominal()
            if not ok:
                last_reason = reason
                print(f'[behavior-e2e] bring-up attempt {attempt}/{_MAX_LAUNCH_ATTEMPTS} '
                      f'did not settle NOMINAL ({reason}); relaunching', flush=True)
                self._teardown_pipeline()
                continue
            try:
                result = drive_to_injection()
            except _PrematureTrip as trip:
                last_reason = str(trip)
                print(f'[behavior-e2e] bring-up attempt {attempt}/{_MAX_LAUNCH_ATTEMPTS} '
                      f'tripped mid-search before injection ({trip}); relaunching',
                      flush=True)
                self._teardown_pipeline()
                continue
            if attempt > 1:
                print(f'[behavior-e2e] reached injection on attempt {attempt}', flush=True)
            return result
        self.fail(
            f'never reached a clean injection across {_MAX_LAUNCH_ATTEMPTS} launch '
            f'attempts (last: {last_reason})')

    def _launch_pipeline(self):
        """Start pipeline_behavior in its own process group (no readiness wait)."""
        # Fresh async preflight for THIS scenario's bridge (the shared server may
        # have been left sync-wedged by a crashed neighbour), then let the server
        # quiesce so the bridge's spawn+stream lands inside the 8 s consumer gate.
        _restore_carla_async()
        time.sleep(_SERVER_QUIESCE_S)
        self.proc = subprocess.Popen(
            _PIPELINE_LAUNCH,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            start_new_session=True,  # own session/process group for a clean SIGINT
            env=os.environ.copy())

    def _teardown_pipeline(self):
        """SIGINT the pipeline's process group and wait for a clean exit.

        SIGINT (never SIGKILL) so the bridge's own signal handler runs: it exits
        its tick loop in order and its try/finally brakes, destroys actors and
        restores async before the group exits. Escalates to SIGTERM only if the
        group ignores SIGINT, still never SIGKILL.
        """
        if self.proc is None:
            return
        proc, self.proc = self.proc, None
        try:
            pgid = os.getpgid(proc.pid)
        except ProcessLookupError:
            return
        try:
            os.killpg(pgid, signal.SIGINT)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=25)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(pgid, signal.SIGTERM)
            except ProcessLookupError:
                return
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                pass  # do NOT SIGKILL; a stray will be reaped by the harness

    # -- helpers ---------------------------------------------------------

    def _spin(self, secs):
        end = time.time() + secs
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _latest_speed(self):
        return self.speed_samples[-1][1] if self.speed_samples else None

    def _latest_mode(self):
        return self.mode_samples[-1][1] if self.mode_samples else None

    def _latest_odd(self):
        return self.odd_samples[-1] if self.odd_samples else None

    def _wait_for_discovery(self, timeout=_DISCOVERY_TIMEOUT_S):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if (self.inject_pub.get_subscription_count() > 0
                    and self.node.count_publishers('/ads_mode') > 0):
                return True
            self._spin(0.1)
        return False

    def _establish_nominal(self):
        """Poll for a STABLE NOMINAL + moving + sim-progressing precondition.

        Returns (True, '') once NOMINAL holds across _CONSEC_NOMINAL_REQUIRED
        samples with ego speed flowing. Returns (False, reason) -- WITHOUT failing
        the test -- if a startup MRM/MRC false-trip is seen or the precondition
        times out, so the caller can relaunch a fresh pipeline.
        """
        consec_nominal = 0
        seen = 0
        deadline = time.time() + _NOMINAL_PRECONDITION_TIMEOUT_S
        while time.time() < deadline:
            self._spin(0.1)
            n = len(self.mode_samples)
            for _t, mode, _fc in self.mode_samples[seen:]:
                if mode in (AdsMode.MRM, AdsMode.MRC):
                    return (False, (
                        f'startup false-trip: {_MODE_NAME.get(mode)} before injection '
                        f'(modes: {[_MODE_NAME.get(m) for _t2, m, _f in self.mode_samples]})'))
                consec_nominal = consec_nominal + 1 if mode == AdsMode.NOMINAL else 0
            seen = n
            speed = self._latest_speed()
            if (consec_nominal >= _CONSEC_NOMINAL_REQUIRED
                    and speed is not None
                    and len(self.speed_samples) >= _MIN_SPEED_SAMPLES_BEFORE_INJECT):
                return (True, '')
        return (False, (
            f'stable NOMINAL not reached within {_NOMINAL_PRECONDITION_TIMEOUT_S}s '
            f'(consec_nominal={consec_nominal}, speed_samples={len(self.speed_samples)}, '
            f'latest_mode={_MODE_NAME.get(self._latest_mode())})'))

    def _raise_if_premature_trip(self, mode_seen):
        """Scan mode samples from `mode_seen` onward; raise _PrematureTrip if the
        pipeline left NOMINAL for MRM/MRC on its own before we injected (a
        retryable transient race, NOT a policy failure). Returns the new index."""
        n = len(self.mode_samples)
        for _t, mode, _fc in self.mode_samples[mode_seen:]:
            if mode in (AdsMode.MRM, AdsMode.MRC):
                raise _PrematureTrip(
                    f'{_MODE_NAME.get(mode)} before injection during search (modes: '
                    f'{[_MODE_NAME.get(m) for _t2, m, _f in self.mode_samples]})')
        return n

    def _await_gate(self, predicate, what):
        """Spin until `predicate(in_junction, dist, speed)` is True. Raises
        _PrematureTrip on a mid-search MRM/MRC (retryable). Returns the ego speed
        at the gate."""
        seen = 0
        deadline = time.time() + _JUNCTION_SEARCH_TIMEOUT_S
        while time.time() < deadline:
            self._spin(0.05)
            seen = self._raise_if_premature_trip(seen)
            odd = self._latest_odd()
            speed = self._latest_speed()
            if odd is not None and speed is not None and \
                    len(self.speed_samples) >= _MIN_SPEED_SAMPLES_BEFORE_INJECT:
                _t, in_junction, dist = odd
                if predicate(in_junction, dist, speed):
                    return speed
        self.fail(
            f'{what} not reached within {_JUNCTION_SEARCH_TIMEOUT_S}s '
            f'(latest odd={self._latest_odd()}, speed={self._latest_speed()}, '
            f'speed_samples={len(self.speed_samples)})')

    def _await_junction_entry(self):
        """Wait for the RISING EDGE of in_junction (the ego just crossed from
        outside to inside a junction) while moving, and return the ego speed at
        entry. Catching the entry edge -- not merely 'currently in a junction',
        which _await_gate would satisfy at the far edge just before the ego coasts
        out -- guarantees the ego is still firmly inside the junction the ~0.4 s
        later when MRM lands, so the selector sees in_junction and picks
        CLEAR_CONFLICT_ZONE rather than the post-exit PROMPT_STOP. Raises
        _PrematureTrip on a mid-search MRM/MRC (retryable)."""
        # Start from the CURRENT ends of both buffers so we only ever act on a
        # FRESH, real-time junction entry -- never a stale rising edge left in the
        # backlog by _establish_nominal (the ego would already be past it).
        odd_seen = len(self.odd_samples)
        mode_seen = len(self.mode_samples)
        prev_in_junction = self.odd_samples[-1][1] if self.odd_samples else None
        deadline = time.time() + _JUNCTION_SEARCH_TIMEOUT_S
        while time.time() < deadline:
            self._spin(0.05)
            mode_seen = self._raise_if_premature_trip(mode_seen)
            while odd_seen < len(self.odd_samples):
                _t, in_junction, _dist = self.odd_samples[odd_seen]
                odd_seen += 1
                rising = prev_in_junction is False and in_junction
                prev_in_junction = in_junction
                speed = self._latest_speed()
                if (rising and speed is not None
                        and speed >= _INJECT_SPEED_GATE_MPS
                        and len(self.speed_samples) >= _MIN_SPEED_SAMPLES_BEFORE_INJECT):
                    return speed
        self.fail(
            f'ego never entered a junction while moving within '
            f'{_JUNCTION_SEARCH_TIMEOUT_S}s (latest odd={self._latest_odd()}, '
            f'speed={self._latest_speed()}, speed_samples={len(self.speed_samples)})')

    def _inject_lidar_drop(self):
        cmd = InjectCmd()
        cmd.target = 'lidar'
        cmd.action = InjectCmd.DROP
        self.inject_pub.publish(cmd)
        return time.time()

    def _await_mode(self, target_mode, deadline_s):
        """Poll up to deadline_s for target_mode; return its first sample or None."""
        deadline = time.time() + deadline_s
        while time.time() < deadline:
            for sample in self.mode_samples:
                if sample[1] == target_mode:
                    return sample
            self._spin(0.05)
        return None

    def _collect(self, secs, stop_on_mrc=True):
        """Spin for up to `secs`, returning early ~1 s after MRC is first seen."""
        deadline = time.time() + secs
        while time.time() < deadline:
            self._spin(0.05)
            if stop_on_mrc:
                t_mrc = next((t for t, m, _f in self.mode_samples if m == AdsMode.MRC), None)
                if t_mrc is not None and time.time() > t_mrc + 1.0:
                    return

    def _first_mrc_time(self):
        return next((t for t, m, _f in self.mode_samples if m == AdsMode.MRC), None)

    def _min_speed_after(self, t0):
        """Minimum ego speed sampled at/after wall time t0 (or +inf if none)."""
        post = [v for t, v in self.speed_samples if t >= t0]
        return min(post) if post else float('inf')

    # -- carla obstacle spawning (aeb scenario) --------------------------

    @staticmethod
    def _actor_speed(actor):
        v = actor.get_velocity()
        return (v.x * v.x + v.y * v.y + v.z * v.z) ** 0.5

    def _find_ego(self, world, timeout=3.0):
        """Locate the ego actor, robustly. Primary: role_name=='ego' (set by the
        bridge). Fallback: since no obstacle or traffic exists yet at the approach
        gate, the ego is the ONLY moving vehicle -- so a lone mover is the ego.
        Retries briefly (with ROS spins) to ride out a just-relaunched pipeline
        whose ego the fresh carla client has not yet enumerated."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            vehicles = list(world.get_actors().filter('vehicle.*'))
            for actor in vehicles:
                if actor.attributes.get('role_name') == 'ego':
                    return actor
            movers = [a for a in vehicles if self._actor_speed(a) > 1.0]
            if len(movers) == 1:
                return movers[0]
            self._spin(0.2)
        return None

    def _spawn_obstacle_in_junction_ahead(self, dist_m):
        """Park a physics-frozen vehicle `dist_m` ahead of the ego along its lane.

        Walks the ego's own waypoint forward via `next()` so the obstacle lands
        in-lane even around a curve, then disables its physics so it sits rock-
        steady (it is still a dynamic actor, so the only_dynamics obstacle sensor
        detects it). Returns (actor, walked_m, spawn_is_junction).
        """
        import carla
        if self._carla_client is None:
            self._carla_client = carla.Client(CARLA_HOST, CARLA_PORT)
            self._carla_client.set_timeout(15.0)
        world = self._carla_client.get_world()
        ego = self._find_ego(world)
        self.assertIsNotNone(ego, 'could not find the ego to place the obstacle')

        cmap = world.get_map()
        wp = cmap.get_waypoint(ego.get_location(), project_to_road=True,
                               lane_type=carla.LaneType.Driving)
        walked = 0.0
        step = 1.0
        while walked < dist_m:
            nxts = wp.next(step)
            if not nxts:
                break
            wp = nxts[0]
            walked += step
        transform = wp.transform
        transform.location.z += 0.3  # lift off the road so it doesn't spawn into it
        bp = world.get_blueprint_library().filter('vehicle.tesla.model3')[0]
        bp.set_attribute('role_name', 'obstacle')
        obstacle = world.try_spawn_actor(bp, transform)
        if obstacle is not None:
            obstacle.set_simulate_physics(False)  # freeze it in the lane
        return obstacle, walked, bool(wp.is_junction)

    # -- Scenario 1: junction_clear --------------------------------------

    def test_junction_clear_keeps_moving_through_junction_then_mrc(self):
        # Drive-to-injection (retried on any pre-injection false-trip): catch the
        # RISING EDGE of in_junction -- the ego has just entered a junction and is
        # moving -- so it is still firmly inside when MRM lands ~0.4 s later and the
        # selector picks CLEAR_CONFLICT_ZONE. (Gating on 'currently in a junction'
        # can instead fire at the far edge, where the ego coasts out before MRM and
        # the selector then sees PROMPT_STOP.)
        def _drive_to_injection():
            v = self._await_junction_entry()
            print(f'[behavior-e2e] junction_clear: just entered junction @ {v:.2f} m/s; '
                  f'injecting LiDAR DROP', flush=True)
            return (self._inject_lidar_drop(), v)

        t_inject, v_at_inject = self.bring_up_and_reach_injection(_drive_to_injection)

        # (a) MRM with FC_SENSOR through the real chain.
        mrm = self._await_mode(AdsMode.MRM, _POST_INJECT_MRM_DEADLINE_S)
        self.assertIsNotNone(
            mrm,
            f'/ads_mode never reached MRM within {_POST_INJECT_MRM_DEADLINE_S}s of the '
            f'LiDAR DROP (modes: {[_MODE_NAME.get(m) for _t, m, _f in self.mode_samples]})')
        self.assertEqual(
            mrm[2], AdsMode.FC_SENSOR,
            f'MRM attributed to {_FC_NAME.get(mrm[2])}, expected FC_SENSOR')
        t_mrm = mrm[0]

        # Observe the through-junction motion + the eventual stop/MRC.
        self._collect(_POST_INJECT_OBSERVE_S)

        # (b) The selected MRM maneuver is CLEAR_CONFLICT_ZONE -- the behavior
        # layer chose the junction-aware maneuver, NOT the M3 blanket PROMPT_STOP.
        post_maneuvers = [m for t, m in self.maneuver_samples if t >= t_inject]
        self.assertIn(
            MrmManeuver.CLEAR_CONFLICT_ZONE, post_maneuvers,
            f'/mrm_maneuver never became CLEAR_CONFLICT_ZONE after the in-junction '
            f'sensor loss (maneuvers: {[_MAN_NAME.get(m) for m in post_maneuvers]}) -- '
            f'the behavior layer did not select the junction-aware maneuver (M3 would '
            f'have blanket-braked with PROMPT_STOP here)')

        # (c) After MRM the ego was observed IN the junction and MOVING -- it kept
        # rolling through the conflict zone rather than dead-stopping on the fault.
        # This "sustained in-junction motion after MRM" is the accepted signature
        # for CLEAR (brief Step 1, reconciled review round 1); a full in_junction
        # true->false *exit* before stopping is out-of-scope under the bridge's
        # throttle=0 brake-only invariant and is covered by mrm_behavior unit tests.
        in_junction_moving = [
            (t, spd) for (t, spd) in self._speeds_at_in_junction_samples() if t >= t_mrm]
        self.assertTrue(
            in_junction_moving,
            'no in-junction /odd_context samples after MRM -- the ego was not seen in '
            'the junction under the maneuver')
        first_t, first_spd = in_junction_moving[0]
        self.assertGreater(
            first_spd, _EGO_MOVING_MPS,
            f'ego was not genuinely moving when first seen in-junction after MRM '
            f'(speed={first_spd:.2f} m/s) -- it stopped on the fault instead of '
            f'clearing the conflict zone')
        moving = [1 for _t, spd in in_junction_moving if spd > _MOVING_EPS_MPS]
        self.assertGreaterEqual(
            sum(moving), _MIN_MOVING_IN_JUNCTION_SAMPLES,
            f'ego did not keep moving through the junction: only {sum(moving)} of '
            f'{len(in_junction_moving)} post-MRM in-junction samples were above '
            f'{_MOVING_EPS_MPS} m/s -- expected sustained motion through the zone')

        # (d) It ultimately coasted to a stop and latched terminal MRC. The MRC
        # latch is itself the mode_manager's proof the REAL ego speed fell below
        # its stop_speed_eps; we corroborate with the MINIMUM post-injection speed
        # (noise-tolerant, unlike the last single sample which can jitter up).
        t_mrc = self._first_mrc_time()
        self.assertIsNotNone(
            t_mrc,
            f'/ads_mode never latched MRC within {_POST_INJECT_OBSERVE_S}s '
            f'(modes: {[_MODE_NAME.get(m) for _t, m, _f in self.mode_samples]})')
        v_min = self._min_speed_after(t_inject)
        self.assertLess(
            v_min, _EPS_STOP_MPS,
            f'ego never physically reached a stop (min post-injection speed '
            f'{v_min:.3f} m/s >= {_EPS_STOP_MPS}) despite MRC latching')
        print(f'[behavior-e2e] junction_clear PROVEN: CLEAR_CONFLICT_ZONE chosen, ego '
              f'moving in-junction after MRM (v0={first_spd:.2f}), MRC latched at '
              f'+{t_mrc - t_inject:.2f}s (v_min={v_min:.3f})', flush=True)

    def _speeds_at_in_junction_samples(self):
        """For each in-junction /odd_context sample, the nearest ego-speed reading."""
        out = []
        for t, in_junction, _dist in self.odd_samples:
            if not in_junction or not self.speed_samples:
                continue
            _st, spd = min(self.speed_samples, key=lambda r: abs(r[0] - t))
            out.append((t, spd))
        return out

    # -- Scenario 2: aeb_in_junction -------------------------------------

    def test_aeb_in_junction_gate_stops_ego_short_then_mrc(self):
        # Drive-to-injection (retried on any pre-injection false-trip): when the
        # ego is approaching (not yet in) a junction while moving, park a
        # stationary vehicle just inside the junction ahead, then inject the sensor
        # loss so the behavior layer commands motion (CLEAR_CONFLICT_ZONE) into it.
        state = {'v': None, 'dist': None, 'walked': None, 'is_junction': None}

        def _drive_to_injection():
            approach_dist = {'d': None}

            def _approach(in_j, dist, spd):
                if (not in_j) and 0.0 < dist <= _AEB_APPROACH_DIST_MAX_M \
                        and spd >= _INJECT_SPEED_GATE_MPS:
                    approach_dist['d'] = dist
                    return True
                return False

            state['v'] = self._await_gate(_approach, 'ego approaching a junction while moving')
            state['dist'] = approach_dist['d']
            self.obstacle, state['walked'], state['is_junction'] = \
                self._spawn_obstacle_in_junction_ahead(
                    state['dist'] + _AEB_OBSTACLE_AHEAD_EXTRA_M)
            self.assertIsNotNone(
                self.obstacle,
                f"failed to spawn the obstacle "
                f"{state['dist'] + _AEB_OBSTACLE_AHEAD_EXTRA_M:.1f}m ahead of the ego "
                f"(spawn point occupied?)")
            print(f"[behavior-e2e] aeb_in_junction: obstacle parked {state['walked']:.1f}m "
                  f"ahead (is_junction={state['is_junction']}); ego approaching @ "
                  f"{state['v']:.2f} m/s (dist_to_junction={state['dist']:.1f}); injecting "
                  f"LiDAR DROP", flush=True)
            return self._inject_lidar_drop()

        t_inject = self.bring_up_and_reach_injection(_drive_to_injection)

        # (a) MRM with FC_SENSOR.
        mrm = self._await_mode(AdsMode.MRM, _POST_INJECT_MRM_DEADLINE_S)
        self.assertIsNotNone(
            mrm,
            f'/ads_mode never reached MRM within {_POST_INJECT_MRM_DEADLINE_S}s of the '
            f'LiDAR DROP (modes: {[_MODE_NAME.get(m) for _t, m, _f in self.mode_samples]})')
        self.assertEqual(mrm[2], AdsMode.FC_SENSOR,
                         f'MRM attributed to {_FC_NAME.get(mrm[2])}, expected FC_SENSOR')
        t_mrm = mrm[0]

        self._collect(_POST_INJECT_OBSERVE_S)

        # (b) The forward obstacle sensor tripped: /collision_risk saw the vehicle.
        obstacle_seen = any(present for t, present, *_ in self.risk_samples if t >= t_inject)
        self.assertTrue(
            obstacle_seen,
            '/collision_risk.obstacle_present was never True after the obstacle was '
            'parked ahead -- the independent obstacle sensor did not detect it')

        # (c) The behavior layer commanded MOTION (CLEAR_CONFLICT_ZONE) -- so any
        # stop is attributable to the AEB gate, not to the planner braking.
        post_maneuvers = [m for t, m in self.maneuver_samples if t >= t_inject]
        self.assertIn(
            MrmManeuver.CLEAR_CONFLICT_ZONE, post_maneuvers,
            f'/mrm_maneuver never became CLEAR_CONFLICT_ZONE (maneuvers: '
            f'{[_MAN_NAME.get(m) for m in post_maneuvers]}) -- the planner was not '
            f'commanding motion, so an AEB-vs-planner distinction would be moot')

        # (d) THE PROOF: during the override, at a coincident moment, the arbiter
        # commanded motion on /cmd_planned while aeb_guard held /cmd at 0 -- the
        # AEB GATE, not the planner, is what brought the ego to rest.
        override_evidence = self._find_aeb_override_coincidence(t_mrm)
        self.assertIsNotNone(
            override_evidence,
            f'no coincident sample where /cmd_planned commanded motion '
            f'(>{_AEB_CMD_MOTION_MIN_MPS} m/s) while /cmd was braked '
            f'(<={_AEB_CMD_BRAKE_MAX_MPS} m/s) during the override -- could not prove '
            f'the AEB gate (not the planner) stopped the ego. '
            f'planned={[round(v, 2) for t, v in self.planned_samples if t >= t_mrm][:20]} '
            f'cmd={[round(v, 2) for t, v in self.cmd_samples if t >= t_mrm][:20]}')
        t_ov, planned_v, cmd_v = override_evidence
        print(f'[behavior-e2e] aeb_in_junction: AEB override proven at +'
              f'{t_ov - t_inject:.2f}s -- /cmd_planned={planned_v:.2f} m/s (planner wants '
              f'to move) while /cmd={cmd_v:.2f} m/s (aeb_guard hard-brake)', flush=True)

        # (e) The ego stopped SHORT: it never entered the junction after injection.
        entered_junction = [t for t, in_j, _d in self.odd_samples if in_j and t >= t_inject]
        self.assertEqual(
            len(entered_junction), 0,
            f'ego entered the junction ({len(entered_junction)} in-junction samples after '
            f'injection) despite the AEB override -- it did NOT stop short of the '
            f'conflict zone as required')

        # (f) It latched terminal MRC, stopped (min post-injection speed is the
        # noise-tolerant corroboration of the MRC latch's own stop proof).
        t_mrc = self._first_mrc_time()
        self.assertIsNotNone(
            t_mrc,
            f'/ads_mode never latched MRC within {_POST_INJECT_OBSERVE_S}s '
            f'(modes: {[_MODE_NAME.get(m) for _t, m, _f in self.mode_samples]})')
        v_min = self._min_speed_after(t_inject)
        self.assertLess(v_min, _EPS_STOP_MPS,
                        f'ego never physically reached a stop (min post-injection speed '
                        f'{v_min:.3f} m/s >= {_EPS_STOP_MPS}) despite MRC latching')
        print(f'[behavior-e2e] aeb_in_junction PROVEN: obstacle detected, AEB overrode a '
              f'motion command, ego stopped SHORT of the junction, MRC latched at '
              f'+{t_mrc - t_inject:.2f}s (v_min={v_min:.3f})', flush=True)

    def _find_aeb_override_coincidence(self, t_mrm):
        """Return (t, planned_v, cmd_v) for the first post-MRM moment where the
        planner commanded motion, the AEB output was ~0, and an obstacle was
        present -- else None. All three streams are matched within a small time
        window since they run asynchronously at ~20 Hz."""
        for tp, planned_v in self.planned_samples:
            if tp < t_mrm or planned_v <= _AEB_CMD_MOTION_MIN_MPS:
                continue
            if not self.cmd_samples:
                continue
            tc, cmd_v = min(self.cmd_samples, key=lambda r: abs(r[0] - tp))
            if abs(tc - tp) > _AEB_COINCIDENCE_S or cmd_v > _AEB_CMD_BRAKE_MAX_MPS:
                continue
            obstacle_here = any(
                present and abs(tr - tp) <= _AEB_COINCIDENCE_S
                for tr, present, *_ in self.risk_samples)
            if obstacle_here:
                return (tp, planned_v, cmd_v)
        return None

    # -- Scenario 3/4 shared helpers (obstacle-class AEB) ----------------

    def _cmd_at(self, t):
        """Nearest /cmd linear.x within _AEB_COINCIDENCE_S of wall time t, else None."""
        if not self.cmd_samples:
            return None
        tc, v = min(self.cmd_samples, key=lambda r: abs(r[0] - t))
        return v if abs(tc - t) <= _AEB_COINCIDENCE_S else None

    def _planned_at(self, t):
        """Nearest /cmd_planned linear.x within _AEB_COINCIDENCE_S of t, else None."""
        if not self.planned_samples:
            return None
        tp, v = min(self.planned_samples, key=lambda r: abs(r[0] - t))
        return v if abs(tp - t) <= _AEB_COINCIDENCE_S else None

    def _ensure_carla_world(self):
        """Lazily create the test-side carla client and return its world."""
        import carla
        if self._carla_client is None:
            self._carla_client = carla.Client(CARLA_HOST, CARLA_PORT)
            self._carla_client.set_timeout(15.0)
        return self._carla_client.get_world()

    def _transform_ahead(self, world, dist_m):
        """Walk the ego's lane forward ~dist_m and return (transform, forward, walked).

        Mirrors _spawn_obstacle_in_junction_ahead's in-lane waypoint walk so an
        obstacle lands in the ego's own lane even around a curve.
        """
        import carla
        ego = self._find_ego(world)
        self.assertIsNotNone(ego, 'could not find the ego to place the obstacle')
        cmap = world.get_map()
        wp = cmap.get_waypoint(ego.get_location(), project_to_road=True,
                               lane_type=carla.LaneType.Driving)
        walked = 0.0
        step = 1.0
        while walked < dist_m:
            nxts = wp.next(step)
            if not nxts:
                break
            wp = nxts[0]
            walked += step
        return wp.transform, wp.transform.get_forward_vector(), walked

    def _spawn_receding_lead(self, dist_m):
        """Spawn a lead vehicle dist_m ahead and give it an immediate forward push
        so it is already receding on its first detection. Physics stays ON so
        set_target_velocity (re-asserted each observe tick) durably drives it away
        from the ego. Returns (actor, forward_vector, walked)."""
        import carla
        world = self._ensure_carla_world()
        transform, forward, walked = self._transform_ahead(world, dist_m)
        transform.location.z += 0.3  # lift off the road so it doesn't spawn into it
        bp = world.get_blueprint_library().filter('vehicle.tesla.model3')[0]
        bp.set_attribute('role_name', 'obstacle')
        lead = world.try_spawn_actor(bp, transform)
        if lead is not None:
            try:
                lead.set_target_velocity(carla.Vector3D(
                    forward.x * _RECEDE_TARGET_SPEED_MPS,
                    forward.y * _RECEDE_TARGET_SPEED_MPS, 0.0))
            except Exception:  # noqa: BLE001 - best-effort initial push
                pass
        return lead, forward, walked

    def _spawn_frozen_walker(self, dist_m):
        """Spawn a physics-frozen pedestrian dist_m ahead in the ego's lane so the
        forward obstacle sensor reports it as CLASS_VRU while the ego closes on it.
        Returns (actor, walked)."""
        world = self._ensure_carla_world()
        transform, _forward, walked = self._transform_ahead(world, dist_m)
        transform.location.z += 1.0  # lift a pedestrian clear of the road surface
        bp = world.get_blueprint_library().filter('walker.pedestrian.*')[0]
        walker = world.try_spawn_actor(bp, transform)
        if walker is not None:
            try:
                walker.set_simulate_physics(False)  # rock-steady in the lane
            except Exception:  # noqa: BLE001 - best-effort freeze
                pass
        return walker, walked

    def _await_open_lane(self):
        """Gate: ego moving at the injection speed on a NON-junction driving lane,
        so an obstacle placed ahead sits on a straight-ish approach. Reuses
        _await_gate's mid-search premature-trip retry semantics."""
        return self._await_gate(
            lambda in_junction, dist, speed:
                (not in_junction) and speed >= _INJECT_SPEED_GATE_MPS,
            'ego moving on an open (non-junction) lane')

    # -- Scenario 3: receding_vehicle_no_brake ---------------------------

    def test_receding_vehicle_no_brake_keeps_cmd(self):
        """A lead VEHICLE pulling away (closing<=0) must NOT trip the AEB: /cmd
        follows the planner's motion command instead of being hard-braked to 0.
        Proves the SAFETY_CASE §2 over-brake fix -- the direction-aware AebReflex
        (T2) -- survives the full real-sim loop: a receding/opening actor is never
        read as an imminent closure.

        NOMINAL throughout (no fault injected): behavior_selector emits NONE, the
        arbiter passes the constant nominal target onto /cmd_planned, so /cmd is
        binary -- the nominal target when the AEB holds off, 0 only if it fires.
        The bridge ignores /cmd under autopilot in NOMINAL, so the assertions are
        on the /cmd TOPIC (what the guard decided), not on ego motion.

        Scope (honest, mirrors aeb_in_junction): this proves the direction gate
        end-to-end on a genuinely-present, nearby receding VEHICLE. The pure
        per-class distance corner (dist < min_dist while receding) is exhaustively
        covered by mrm_aeb's unit tests; here TTC is the receding sentinel because
        closing<=0, exactly as the bridge computes it."""
        def _drive_to_setup():
            v = self._await_open_lane()
            lead, forward, walked = self._spawn_receding_lead(_RECEDE_SPAWN_AHEAD_M)
            self.obstacle = lead
            self.assertIsNotNone(
                lead, f'failed to spawn the receding lead {_RECEDE_SPAWN_AHEAD_M:.1f}m '
                f'ahead of the ego (spawn point occupied?)')
            print(f'[behavior-e2e] receding_no_brake: lead spawned {walked:.1f}m ahead @ '
                  f'ego {v:.2f} m/s; holding it away at {_RECEDE_TARGET_SPEED_MPS:.0f} m/s',
                  flush=True)
            return (time.time(), lead, forward)

        t_spawn, lead, forward = self.bring_up_and_reach_injection(_drive_to_setup)

        # Hold the lead receding and watch /cmd across the observation window.
        import carla
        target = carla.Vector3D(forward.x * _RECEDE_TARGET_SPEED_MPS,
                                forward.y * _RECEDE_TARGET_SPEED_MPS, 0.0)
        end = time.time() + _RECEDE_OBSERVE_S
        while time.time() < end:
            try:
                lead.set_target_velocity(target)
            except Exception:  # noqa: BLE001 - lead may leave range / be torn down
                pass
            self._spin(0.05)

        # (a) The pipeline stayed NOMINAL -- no spurious MRM/MRC -- so /cmd_planned
        # is the passed-through nominal target and any /cmd==0 could only be the AEB.
        bad_modes = [_MODE_NAME.get(m) for t, m, _f in self.mode_samples
                     if t >= t_spawn and m in (AdsMode.MRM, AdsMode.MRC)]
        self.assertEqual(
            bad_modes, [],
            f'pipeline left NOMINAL during the receding observation (saw {bad_modes}); '
            f'a mode override would confound the AEB /cmd attribution')

        # (b) The lead was detected as a receding VEHICLE for a sustained window.
        receding = [(t, cs, d, ttc) for (t, p, cls, cs, d, ttc) in self.risk_samples
                    if t >= t_spawn and p and cls == CollisionRisk.CLASS_VEHICLE
                    and cs <= _RECEDE_CLOSING_MAX_MPS]
        self.assertGreaterEqual(
            len(receding), _RECEDE_MIN_RECEDING_SAMPLES,
            f'did not observe a sustained receding VEHICLE: only {len(receding)} samples '
            f'with class==VEHICLE and closing<=0 (risk classes seen while present: '
            f'{sorted({cls for _t, p, cls, *_r in self.risk_samples if p})})')
        min_closing = min(cs for _t, cs, _d, _ttc in receding)
        self.assertLessEqual(
            min_closing, _RECEDE_GENUINE_CLOSING_MPS,
            f'lead never genuinely receded (min closing {min_closing:+.2f} m/s > '
            f'{_RECEDE_GENUINE_CLOSING_MPS}) -- was it actually pulling away?')

        # (c) THE PROOF: at no receding moment did the AEB force /cmd to 0. Match
        # each receding-VEHICLE risk sample to the nearest /cmd; a braked one is a
        # violation, a motion one corroborates the planner command reached the gate.
        braked = []
        moving_cmd = 0
        for (t, cs, d, ttc) in receding:
            cmd_v = self._cmd_at(t)
            if cmd_v is None:
                continue
            if cmd_v <= _AEB_CMD_BRAKE_MAX_MPS:
                braked.append((round(cs, 2), round(d, 2), round(cmd_v, 2)))
            elif cmd_v > _CMD_MOTION_MIN_MPS:
                moving_cmd += 1
        self.assertEqual(
            braked, [],
            f'AEB hard-braked /cmd to 0 while the VEHICLE was RECEDING (closing<=0) -- '
            f'the over-brake the §2 fix forbids. Offending (closing,dist,cmd): {braked[:10]}')
        self.assertGreater(
            moving_cmd, 0,
            'no receding-sample /cmd carried motion -- cannot confirm the planner '
            'command actually passed through the AEB gate unbraked')
        dmin = min(d for _t, _cs, d, _ttc in receding)
        print(f'[behavior-e2e] receding_no_brake PROVEN: {len(receding)} receding VEHICLE '
              f'samples (min closing {min_closing:+.2f} m/s, nearest {dmin:.1f} m), AEB never '
              f'forced /cmd to 0; {moving_cmd} carried motion through the gate', flush=True)

    # -- Scenario 4: vru_approaching_earlier_brake -----------------------

    def test_vru_approaching_brakes_earlier_than_vehicle(self):
        """A pedestrian (CLASS_VRU) approaching in-path must trip the AEB EARLIER
        (larger TTC / distance margin) than a vehicle would. Proves the per-class,
        direction-aware AebReflex (T2) + the bridge's type_id classification (T3)
        end-to-end: the guard reads the walker as a VRU and hard-brakes /cmd at a
        range where a VEHICLE-classed obstacle would still be let through.

        NOMINAL throughout (no fault injected): /cmd_planned carries the constant
        nominal target, so /cmd==0 is unambiguously the AEB gate (not the planner),
        and the autopilot ego brakes for the pedestrian on its own so there is no
        collision to muddy the run. Assertions are on the /cmd TOPIC."""
        def _drive_to_setup():
            v = self._await_open_lane()
            walker, walked = self._spawn_frozen_walker(_VRU_SPAWN_AHEAD_M)
            self.obstacle = walker
            self.assertIsNotNone(
                walker, f'failed to spawn the walker {_VRU_SPAWN_AHEAD_M:.1f}m ahead '
                f'of the ego (spawn point occupied?)')
            print(f'[behavior-e2e] vru_earlier: walker spawned {walked:.1f}m ahead @ ego '
                  f'{v:.2f} m/s; observing the approach', flush=True)
            return time.time()

        t_spawn = self.bring_up_and_reach_injection(_drive_to_setup)

        # Watch the approach (the ego's own autopilot decelerates for the walker).
        self._spin(_VRU_OBSERVE_S)

        # (a) Stayed NOMINAL -> /cmd_planned is the nominal target, /cmd==0 == AEB.
        bad_modes = [_MODE_NAME.get(m) for t, m, _f in self.mode_samples
                     if t >= t_spawn and m in (AdsMode.MRM, AdsMode.MRC)]
        self.assertEqual(
            bad_modes, [],
            f'pipeline left NOMINAL during the VRU approach (saw {bad_modes})')

        # (b) The pedestrian was classified CLASS_VRU while present.
        vru_present = [(t, cs, d, ttc) for (t, p, cls, cs, d, ttc) in self.risk_samples
                       if t >= t_spawn and p and cls == CollisionRisk.CLASS_VRU]
        self.assertGreaterEqual(
            len(vru_present), _VRU_MIN_SAMPLES,
            f'walker not classified CLASS_VRU enough: only {len(vru_present)} samples '
            f'(risk classes seen while present: '
            f'{sorted({cls for _t, p, cls, *_r in self.risk_samples if p})})')

        # (c) It was seen APPROACHING (closing>0) -- the direction the reflex acts on.
        approaching = [(t, cs, d, ttc) for (t, cs, d, ttc) in vru_present if cs > 0.0]
        self.assertTrue(
            approaching,
            'the VRU was never seen approaching (closing>0) -- cannot exercise the AEB')

        # (d) THE PROOF: gather every moment where the obstacle is an approaching
        # VRU in the band where a VEHICLE would NOT brake yet (ttc>ttc_vehicle AND
        # dist>min_dist_vehicle) yet a VRU DOES (ttc<=ttc_vru OR dist<=min_dist_vru)
        # and the AEB held /cmd at 0 while the planner (/cmd_planned) still commanded
        # motion. That band is exactly the VRU's larger margin, and /cmd==0 there
        # with /cmd_planned>0 shows the AEB -- not the planner -- did the braking.
        #
        # We collect ALL such samples rather than take the first: the fast ego's
        # very first detection can land right at the ttc_vehicle edge (~1.55 s),
        # but as the ego decelerates for the walker the AEB keeps holding /cmd at 0
        # deep in the band (e.g. dist ~5 m -- inside min_dist_vru=8 but well outside
        # a vehicle's min_dist=3 -- and ttc back up ~2 s). Requiring only that the
        # SET is non-empty makes the pass robust to where the first frame lands; we
        # then report the clearest in-band sample (largest TTC <= ttc_vru).
        proofs = []
        for (t, cs, d, ttc) in approaching:
            fires_as_vru = ttc <= _TTC_VRU_S or d <= _MIN_DIST_VRU_M
            vehicle_would_not = ttc > _TTC_VEHICLE_S and d > _MIN_DIST_VEHICLE_M
            if not (fires_as_vru and vehicle_would_not):
                continue
            cmd_v = self._cmd_at(t)
            planned_v = self._planned_at(t)
            if (cmd_v is not None and cmd_v <= _AEB_CMD_BRAKE_MAX_MPS
                    and planned_v is not None and planned_v > _CMD_MOTION_MIN_MPS):
                proofs.append((cs, d, ttc, cmd_v, planned_v))
        self.assertTrue(
            proofs,
            'no sample where the AEB braked /cmd to 0 on an APPROACHING VRU in the '
            'VRU-only band (a vehicle at the same TTC/distance would not have braked) '
            f'while the planner commanded motion. approaching-VRU (closing,dist,ttc): '
            f'{[(round(cs, 1), round(d, 1), round(ttc, 1)) for _t, cs, d, ttc in approaching][:12]}')
        # Report the clearest demonstrator: the largest TTC still within the VRU TTC
        # band (a crisp "a vehicle would not fire on TTC here"); fall back to the
        # largest TTC overall (a pure distance-gate demonstrator) if none is <=ttc_vru.
        in_band = [p for p in proofs if p[2] <= _TTC_VRU_S]
        cs, d, ttc, cmd_v, planned_v = max(in_band or proofs, key=lambda p: p[2])
        print(f'[behavior-e2e] vru_earlier PROVEN ({len(proofs)} VRU-only-band brake '
              f'samples): AEB braked /cmd={cmd_v:.2f} on an approaching VRU at dist={d:.1f} m, '
              f'ttc={ttc:.2f} s (closing={cs:+.2f}) -- a VEHICLE needs ttc<={_TTC_VEHICLE_S} '
              f'or dist<={_MIN_DIST_VEHICLE_M}, so it would NOT have braked here -- while '
              f'/cmd_planned={planned_v:.2f}', flush=True)


@launch_testing.post_shutdown_test()
class TestCarlaBehaviorProcessExit(unittest.TestCase):
    """generate_test_description launched nothing (each scenario manages its own
    pipeline), so proc_info is empty and this passes vacuously -- keeping a
    CARLA-down colcon test green and asserting nothing spurious when up."""

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
