"""End-to-end integration test for the REAL CARLA MRM loop (M3 capstone).

Brings up pipeline_carla.launch.py -- the CARLA sync-mode bridge (the single
world.tick() owner: publishes /carla/lidar, /carla/ego_speed, /cmd_nominal;
subscribes /ads_mode, /cmd; autopilot in NOMINAL, brake via /cmd in MRM), a
comms-only synthetic_source stub, and the real M1 consumer chain (fault
injector -> safety monitor -> mode manager[speed_source=ego_speed] -> arbiter)
-- via launch_testing, then proves that dropping the LiDAR at the ROS layer
(/inject DROP, reusing the M1 injector) drives /ads_mode
NOMINAL -> MRM(FC_SENSOR) AND *physically* decelerates the simulated ego to a
stop, after which the mode manager -- seeing the REAL /carla/ego_speed fall
below its stop_speed_eps -- latches terminal MRC. This is the M3 capstone gate:
it closes the loop end-to-end against a live physics sim.

Fail-safe invariant this test is the capstone proof of: a LiDAR sensor loss,
detected purely through the real bridge/monitor/mode-manager chain, must be
sufficient to command a Minimum Risk Maneuver that brings the real vehicle to a
Minimum Risk Condition (full stop, latched) -- no synthetic speed shortcut, the
ego's own simulated velocity is what trips MRC.

Determinism over a live physics sim (per the design + Codex robustness review):
  - CARLA-down => SKIP cleanly (TCP probe), so colcon test stays 0-failures in
    CI where no server runs; CARLA-up => RUN + PASS.
  - No fixed sleeps: poll for a STABLE NOMINAL precondition; a false MRC/MRM
    before injection fails fast (guards the startup TimerAction ordering).
  - Injection is gated on sim progress (a minimum /carla/lidar frame count and
    the ego actually moving), not wallclock, since the bridge owns a fixed
    delta tick.
  - The physical-stop assertion is NOISE-TOLERANT (no strict per-sample
    monotonicity): min speed below eps, a significant peak-to-final drop, and a
    downward first-third/last-third trend.
  - CARLA is ALWAYS restored to async in teardown (best-effort, direct carla
    API), so a failing run can never leave the shared server sync-wedged for
    the next one -- independent of the bridge's own shutdown restore.
"""
import os
import socket
import time
import unittest

import launch
import launch.actions
import launch.launch_description_sources
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy
from ament_index_python.packages import get_package_share_directory
from mrm_msgs.msg import AdsMode, InjectCmd
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32

# --- CARLA endpoint (a server is expected to already be up + healthy) --------
CARLA_HOST = '127.0.0.1'
CARLA_PORT = 2000

# --- Timing / gate constants (evidence-based; see the observed manual run) ---
# pipeline_carla holds the consumer chain behind an 8 s TimerAction while the
# bridge connects + spawns + starts streaming, so /ads_mode + /inject wiring do
# not appear until ~8 s. 60 s leaves ample headroom over CARLA spawn jitter.
_DISCOVERY_TIMEOUT_S = 60.0

# How long to poll for the stable NOMINAL + moving + lidar-flowing precondition
# once the graph is discovered. Observed: satisfied within ~0.5 s of discovery
# (autopilot is already cruising ~8 m/s by the time consumers start).
_NOMINAL_PRECONDITION_TIMEOUT_S = 30.0

# NOMINAL must hold across this many consecutive /ads_mode samples before we
# trust it (rejects a transient first reading); ~3 samples @ 20 Hz.
_CONSEC_NOMINAL_REQUIRED = 3

# The ego must be moving at least this fast (m/s) before we inject, so the
# peak-to-stop drop we later assert on is unambiguous. Autopilot cruises ~8 m/s.
_INJECT_SPEED_GATE_MPS = 2.0

# Minimum /carla/lidar frames received before injecting: ties the trigger to
# real sim progress (the bridge owns a fixed-delta tick), not wallclock. ~74
# frames had arrived by the time NOMINAL settled in the observed run.
_MIN_LIDAR_FRAMES_BEFORE_INJECT = 20

# Deadline from injection within which /ads_mode must reach MRM. Monitor trips
# SENSOR-LOST after lidar.timeout_sec=0.2 x 3 misses (~0.6 s); observed MRM at
# ~0.33 s. 10 s is generous headroom without masking a real regression.
_POST_INJECT_MRM_DEADLINE_S = 10.0

# Window (from MRM) to observe the physical stop AND the MRC latch. Observed
# full stop + MRC by ~3.2 s; 25 s tolerates a much slower decel / MRC latency.
_STOP_AND_MRC_WINDOW_S = 25.0

# Speed (m/s) at or below which we consider the ego physically stopped for the
# stop assertion. Deliberately looser than the mode_manager's own
# stop_speed_eps (0.05) that gates MRC, so the physical-stop check clears before
# MRC and neither masks the other. Observed final speed 0.000.
_EPS_STOP_MPS = 0.2

# The peak-to-final speed drop must be at least this large to count as a real
# deceleration (not sensor noise around a low speed). Observed drop ~8 m/s.
_MIN_STOP_DROP_MPS = 0.5

# v_peak must exceed this for the drop to be meaningful (the ego was genuinely
# moving when we injected). Observed v_peak ~8 m/s.
_EGO_MOVING_MPS = 1.0

_MODE_NAME = {
    AdsMode.NOMINAL: 'NOMINAL', AdsMode.DEGRADED: 'DEGRADED', AdsMode.MRM: 'MRM',
    AdsMode.MRC: 'MRC', AdsMode.RECOVERY: 'RECOVERY',
}
_FC_NAME = {AdsMode.FC_NONE: 'FC_NONE', AdsMode.FC_SENSOR: 'FC_SENSOR', AdsMode.FC_COMMS: 'FC_COMMS'}


def _carla_up(host: str = CARLA_HOST, port: int = CARLA_PORT, timeout: float = 2.0) -> bool:
    """Return True iff the CARLA RPC port accepts a TCP connection.

    A pure socket probe (no `import carla`) so the SKIP decision is independent
    of whether the client egg is importable, and cheap enough to call from both
    generate_test_description() and the @skipUnless decorator.
    """
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def _restore_carla_async(host: str = CARLA_HOST, port: int = CARLA_PORT) -> None:
    """Best-effort: force the CARLA world back to asynchronous mode.

    Used both as a preflight (un-wedge a prior sync-crashed run before we launch
    our own bridge) and in teardown (guarantee we never leave the shared server
    frozen waiting for ticks, even if the test failed before the bridge's own
    shutdown restore could run). Every failure is swallowed -- this is a safety
    net, never a reason to fail the test.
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
    except Exception:  # noqa: BLE001 - best-effort safety net
        pass


# Probe CARLA ONCE at import time and reuse the result for BOTH the launch
# decision (generate_test_description) and the skip decision (@skipUnless).
# Probing twice invited a sub-second up->down race where the decorator decided
# RUN while generate launched NOTHING -- the test methods would then run against
# an empty graph and burn the full discovery timeout before failing spuriously.
# One constant keeps the two decisions in lockstep.
_CARLA_UP = _carla_up()


def generate_test_description():
    if not _CARLA_UP:
        # No server: launch NOTHING (so no carla_bridge_node is spawned to crash
        # against a dead endpoint). The test methods @skipUnless(_CARLA_UP) then
        # SKIP, and post-shutdown assertExitCodes([]) passes vacuously -- so the
        # suite stays 0-failures in CI where CARLA is absent.
        return launch.LaunchDescription([launch_testing.actions.ReadyToTest()])

    # Server is up: un-wedge any prior sync-crashed run BEFORE our bridge takes
    # the world into sync mode, so a poisoned server can't fail this run.
    _restore_carla_async()

    launch_file = os.path.join(
        get_package_share_directory('mrm_bringup'), 'launch', 'pipeline_carla.launch.py')
    assert os.path.isfile(launch_file), f'pipeline launch file not found at {launch_file}'

    pipeline = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(launch_file))

    return launch.LaunchDescription([
        pipeline,
        launch_testing.actions.ReadyToTest(),
    ])


@unittest.skipUnless(
    _CARLA_UP, f'CARLA server not reachable on {CARLA_HOST}:{CARLA_PORT}')
class TestCarlaE2E(unittest.TestCase):
    """Active test: runs while the real CARLA pipeline processes are alive."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = Node('carla_e2e_test')
        # (wall_time, mode, fault_class) for every /ads_mode message.
        self.mode_samples = []
        self.node.create_subscription(
            AdsMode, '/ads_mode',
            lambda m: self.mode_samples.append((time.time(), m.mode, m.fault_class)), 20)
        # (wall_time, speed) for every /carla/ego_speed message.
        self.speed_samples = []
        self.node.create_subscription(
            Float32, '/carla/ego_speed',
            lambda m: self.speed_samples.append((time.time(), m.data)), 20)
        # Count only -- ties injection to real sim progress.
        self.lidar_count = 0
        self.node.create_subscription(
            PointCloud2, '/carla/lidar', self._on_lidar, 10)
        self.inject_pub = self.node.create_publisher(InjectCmd, '/inject', 10)

    def tearDown(self):
        # Guaranteed async restore even if the test body raised: the bridge's own
        # try/finally normally does this on SIGINT, but a test failure here must
        # never leave the shared server sync-wedged for the next run.
        _restore_carla_async()
        self.node.destroy_node()

    # -- helpers ---------------------------------------------------------

    def _on_lidar(self, _msg):
        self.lidar_count += 1

    def _spin(self, secs):
        end = time.time() + secs
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _latest_speed(self):
        return self.speed_samples[-1][1] if self.speed_samples else None

    def _latest_mode(self):
        return self.mode_samples[-1][1] if self.mode_samples else None

    def _wait_for_discovery(self, timeout=_DISCOVERY_TIMEOUT_S):
        """Wait until /inject has a subscriber (fault_injector) and /ads_mode a
        publisher (mode_manager) -- both behind the 8 s consumer TimerAction, so
        DDS cross-process discovery here can legitimately take >8 s.
        """
        deadline = time.time() + timeout
        while time.time() < deadline:
            if (self.inject_pub.get_subscription_count() > 0
                    and self.node.count_publishers('/ads_mode') > 0):
                return True
            self._spin(0.1)
        return False

    def _await_nominal_precondition(self):
        """Poll for a STABLE NOMINAL + moving + lidar-flowing precondition.

        Returns v_peak (the ego speed at the moment the precondition is met).
        Fails fast if MRM/MRC is ever observed before injection (that would mean
        the startup TimerAction ordering regressed and the monitor false-tripped
        on missing lidar during bridge startup).
        """
        consec_nominal = 0
        seen = 0
        deadline = time.time() + _NOMINAL_PRECONDITION_TIMEOUT_S
        while time.time() < deadline:
            self._spin(0.1)
            n = len(self.mode_samples)
            for _t, mode, _fc in self.mode_samples[seen:]:
                self.assertNotIn(
                    mode, (AdsMode.MRM, AdsMode.MRC),
                    f'startup false-trip: {_MODE_NAME.get(mode)} observed BEFORE '
                    f'injection (mode timeline: '
                    f'{[_MODE_NAME.get(m) for _tt, m, _ff in self.mode_samples]}) -- '
                    f'the consumer-chain TimerAction / startup ordering has '
                    f'regressed and the monitor tripped on missing lidar during '
                    f'bridge startup')
                consec_nominal = consec_nominal + 1 if mode == AdsMode.NOMINAL else 0
            seen = n
            speed = self._latest_speed()
            if (consec_nominal >= _CONSEC_NOMINAL_REQUIRED
                    and speed is not None and speed >= _INJECT_SPEED_GATE_MPS
                    and self.lidar_count >= _MIN_LIDAR_FRAMES_BEFORE_INJECT):
                return speed
        self.fail(
            f'stable NOMINAL precondition not reached within '
            f'{_NOMINAL_PRECONDITION_TIMEOUT_S}s (consec_nominal={consec_nominal}, '
            f'latest_speed={self._latest_speed()}, lidar_frames={self.lidar_count}, '
            f'latest_mode={_MODE_NAME.get(self._latest_mode())})')

    def _await_mode(self, target_mode, deadline_s):
        """Poll up to deadline_s for target_mode to appear on /ads_mode.

        Returns the (wall_time, mode, fault_class) sample of the FIRST occurrence,
        or None if it never appeared within the window.
        """
        deadline = time.time() + deadline_s
        while time.time() < deadline:
            for sample in self.mode_samples:
                if sample[1] == target_mode:
                    return sample
            self._spin(0.05)
        return None

    # -- the capstone test ----------------------------------------------

    def test_lidar_loss_trips_mrm_and_physically_stops_ego(self):
        self.assertTrue(
            self._wait_for_discovery(),
            f'CARLA pipeline did not come up / match topics within '
            f'{_DISCOVERY_TIMEOUT_S}s (no /inject subscriber [fault_injector] or '
            f'/ads_mode publisher [mode_manager] -- consumer TimerAction?)')

        v_peak = self._await_nominal_precondition()
        print(f'[carla-e2e] NOMINAL confirmed: v_peak={v_peak:.2f} m/s, '
              f'lidar_frames={self.lidar_count}', flush=True)
        self.assertGreater(
            v_peak, _EGO_MOVING_MPS,
            f'ego was not genuinely moving at injection (v_peak={v_peak:.2f} m/s)')

        # Inject the LiDAR DROP (sim-progress gated by the precondition above).
        t_inject = time.time()
        cmd = InjectCmd()
        cmd.target = 'lidar'
        cmd.action = InjectCmd.DROP
        self.inject_pub.publish(cmd)
        print(f'[carla-e2e] injected LiDAR DROP at v_peak={v_peak:.2f} m/s', flush=True)

        # (c) MRM with FC_SENSOR through the real bridge/monitor/mode-manager chain.
        mrm = self._await_mode(AdsMode.MRM, _POST_INJECT_MRM_DEADLINE_S)
        self.assertIsNotNone(
            mrm,
            f'/ads_mode never reached MRM within {_POST_INJECT_MRM_DEADLINE_S}s of '
            f'injecting the LiDAR DROP (modes: '
            f'{[_MODE_NAME.get(m) for _t, m, _f in self.mode_samples]}) -- sensor '
            f'loss was not detected through the real chain')
        self.assertEqual(
            mrm[2], AdsMode.FC_SENSOR,
            f'MRM reached but attributed to {_FC_NAME.get(mrm[2])}, expected '
            f'FC_SENSOR -- LiDAR is the only injected fault (comms stub stays '
            f'healthy)')
        print(f'[carla-e2e] MRM reached at +{mrm[0]-t_inject:.2f}s '
              f'fault_class={_FC_NAME.get(mrm[2])}', flush=True)

        # (d) Physical stop + MRC latch. Collect until MRC seen, then a little
        # more, or until the window closes.
        t_mrm = mrm[0]
        t_mrc = None
        deadline = time.time() + _STOP_AND_MRC_WINDOW_S
        while time.time() < deadline:
            self._spin(0.05)
            if t_mrc is None:
                for t, mode, _fc in self.mode_samples:
                    if mode == AdsMode.MRC:
                        t_mrc = t
                        break
            if t_mrc is not None and time.time() > t_mrc + 1.0:
                break

        # Speed trajectory from injection onward (v_peak included as the anchor).
        post = [(t, v) for (t, v) in self.speed_samples if t >= t_inject]
        self.assertGreaterEqual(
            len(post), 6,
            f'too few /carla/ego_speed samples after injection ({len(post)}) to '
            f'judge the deceleration -- bridge stopped publishing ego speed?')
        speeds = [v for _t, v in post]
        v_final = speeds[-1]
        v_min = min(speeds)

        # Downsampled trajectory for the report / failure diagnostics.
        traj = []
        last_t = None
        for t, v in post:
            if last_t is None or (t - last_t) >= 0.5:
                traj.append((round(t - t_inject, 2), round(v, 3)))
                last_t = t
        print(f'[carla-e2e] ego_speed trajectory (t_since_inject, m/s): {traj}', flush=True)
        print(f'[carla-e2e] v_peak={v_peak:.2f} v_min={v_min:.3f} v_final={v_final:.3f}',
              flush=True)

        # (i) The ego physically reached a stop within the window.
        self.assertLess(
            v_min, _EPS_STOP_MPS,
            f'ego never physically stopped: min speed {v_min:.3f} m/s stayed at/above '
            f'eps_stop={_EPS_STOP_MPS} m/s within {_STOP_AND_MRC_WINDOW_S}s of MRM '
            f'(trajectory: {traj})')

        # (ii) The peak-to-final drop is a real, significant deceleration.
        drop = v_peak - v_final
        self.assertGreaterEqual(
            drop, _MIN_STOP_DROP_MPS,
            f'peak-to-final speed drop {drop:.3f} m/s (v_peak={v_peak:.2f}, '
            f'v_final={v_final:.3f}) is below the {_MIN_STOP_DROP_MPS} m/s minimum '
            f'-- no real deceleration observed')

        # (iii) Downward trend, robust to physics jitter (no per-sample
        # monotonicity): median of the first third > median of the last third.
        third = max(1, len(speeds) // 3)
        first_med = sorted(speeds[:third])[third // 2]
        last_med = sorted(speeds[-third:])[third // 2]
        self.assertGreater(
            first_med, last_med,
            f'speed did not trend downward: first-third median {first_med:.3f} m/s '
            f'is not greater than last-third median {last_med:.3f} m/s '
            f'(trajectory: {traj})')

        # (Full-loop) MRC latched: the mode_manager, fed the REAL /carla/ego_speed,
        # saw the ego stop and committed to terminal MRC -- this is the end-to-end
        # proof of Task 3's real-ego-speed vehicle_stopped path.
        self.assertIsNotNone(
            t_mrc,
            f'/ads_mode never latched MRC within {_STOP_AND_MRC_WINDOW_S}s of MRM '
            f'even though the ego physically stopped (v_min={v_min:.3f} m/s) -- the '
            f'real-ego-speed vehicle_stopped path (mode_manager speed_source='
            f'ego_speed) did not close the loop (modes: '
            f'{[_MODE_NAME.get(m) for _t, m, _f in self.mode_samples]})')
        print(f'[carla-e2e] MRC latched at +{t_mrc-t_mrm:.2f}s after MRM; '
              f'full loop NOMINAL->MRM(FC_SENSOR)->stop->MRC proven', flush=True)
        print('[carla-e2e] teardown will restore CARLA async settings (best-effort)',
              flush=True)


@launch_testing.post_shutdown_test()
class TestCarlaProcessExit(unittest.TestCase):
    """Runs after all pipeline processes have been shut down.

    The bridge disables rclpy's own signal handling and instead flips a stop
    flag on SIGINT/SIGTERM, so its tick loop exits in order and its try/finally
    restores async + destroys actors before a clean rc=0 exit (verified: all six
    processes finish cleanly on launch shutdown). So the synthetic template's
    plain assertExitCodes applies with no bridge-specific leniency needed.

    When CARLA was down, generate_test_description launched nothing, so
    proc_info is empty and this passes vacuously -- keeping CI green.
    """

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
