"""Bring up the FULL context/ODD-aware MRM behavior pipeline against the REAL
CARLA bridge (M4 capstone): pipeline_carla.launch.py's LiDAR-loss loop, PLUS
the behavior layer (Tasks 1-7) that picks a context-appropriate maneuver
instead of always braking to a stop, PLUS an independent AEB channel that has
the final say on `/cmd`.

Topic/process chain for this launch:

  carla_bridge_node --/carla/lidar--> fault_injector --/lidar--> safety_monitor
  synthetic_source  --/carla/comms_heartbeat--> fault_injector --/comms_heartbeat--> safety_monitor
  safety_monitor --/health--> mode_manager --/ads_mode-->
  carla_bridge_node --/carla/ego_speed--> mode_manager (REAL ego speed -> vehicle_stopped)
  carla_bridge_node --/odd_context--> behavior_selector
  mode_manager --/ads_mode--> behavior_selector --/mrm_maneuver--> arbiter
  carla_bridge_node --/cmd_nominal--> arbiter
  carla_bridge_node --/carla/ego_speed--> arbiter (non-re-accel clamp)
  arbiter --/cmd_planned--> aeb_guard
  carla_bridge_node --/collision_risk--> aeb_guard
  aeb_guard --/cmd--> carla_bridge_node

carla_bridge_node owns the CARLA synchronous tick exactly as in
pipeline_carla.launch.py: it publishes /carla/lidar, /carla/ego_speed,
/cmd_nominal, /odd_context and /collision_risk, and subscribes /ads_mode and
/cmd. The CARLA server itself is started separately via
carla/docker-compose.yml -- this launch assumes the RPC port (2000) is
already up + healthy.

synthetic_source runs here as a comms-ONLY stub (publish_lidar=False,
publish_cmd=False, publish_comms=True): its /carla/lidar and /cmd_nominal
publishers/timers are never created, so carla_bridge_node is structurally the
only source of those two topics, while synthetic_source keeps the monitor's
comms channel healthy without needing the full remote-ops stack.

mode_manager runs with speed_source='ego_speed' so vehicle_stopped is
computed from the REAL simulated ego speed on /carla/ego_speed, exactly as in
pipeline_carla.launch.py.

behavior_selector (Task 5) replaces the M1/M3 pipelines' implicit "always
PROMPT_STOP" arbiter default: it fuses /ads_mode + /odd_context (map geometry
around the ego, published by carla_bridge_node every tick) with the static
odd.yaml policy flags into a mrm::BehaviorContext, runs the pure decision
cascade (Task 2), and publishes /mrm_maneuver -- e.g. CLEAR_CONFLICT_ZONE
instead of an immediate stop while the ego is inside a junction on sensor
loss.

arbiter (unchanged wiring from pipeline_carla.launch.py, now consuming the
richer /mrm_maneuver stream from behavior_selector instead of a fixed
maneuver) executes the selected maneuver's speed/lateral profile and
publishes the result on /cmd_planned -- NOT /cmd. /cmd_planned is the
ARBITRATED-BUT-NOT-YET-AEB-CHECKED command.

aeb_guard (Task 6) is the FINAL gate on /cmd: it sits BETWEEN the arbiter and
the bridge, subscribing /cmd_planned (the arbiter's output) and
/collision_risk (carla_bridge_node's independent forward obstacle sensor --
NOT derived from the LiDAR, so it survives a LiDAR-loss MRM), and publishes
/cmd. On every /cmd_planned tick it passes the planned command through
unless the pure AebReflex override (Task 3) trips on TTC/distance, in which
case it hard-brakes regardless of which maneuver the behavior/arbiter layers
are currently executing. carla_bridge_node's own /cmd subscription is
therefore fed by aeb_guard's output, never arbiter's directly -- the arbiter
no longer talks to the bridge at all.

Startup ordering (why the consumer chain is delayed): carla_bridge_node needs
a few seconds to connect to the simulator, spawn the ego and start its 20 Hz
tick before its FIRST /carla/lidar frame appears (~4-5 s observed).
safety_monitor, by contrast, seeds last-seen at construction and trips
SENSOR-LOST after only ~0.6 s (lidar.timeout_sec 0.2 x 3 misses) without
/lidar. Because the mode FSM COMMITS on MRM (never reverts on recovery) and
latches terminal MRC once the ego is stopped, that startup-only false
SENSOR-LOST would permanently pin the pipeline in MRC even though lidar flows
fine afterward. So the WHOLE consumer chain -- fault_injector,
safety_monitor, mode_manager, behavior_selector, arbiter AND aeb_guard -- is
wrapped in a single TimerAction: it starts only after the bridge is already
streaming, so the monitor's first tick sees fresh lidar and behavior_selector
/ aeb_guard see a live /odd_context / /collision_risk from their very first
tick rather than the pre-declare_parameter defaults. The synthetic +
remote-ops pipelines do NOT need this because synthetic_source publishes
/carla/lidar from t~=0. The bridge and the comms stub start at t=0; only the
consumers wait.

Known limitation (fixed wall-clock gate): _CONSUMER_STARTUP_DELAY_SEC is a
wall-clock startup gate, not a topic-readiness gate, so the safety monitor is
deliberately OFFLINE for the first ~8 s of every run, and the margin is tuned
for this host -- a much slower host / CI runner could still have the bridge
not yet streaming when the timer fires, re-opening the startup false-trip
window. See pipeline_carla.launch.py's module docstring for the same
follow-up note (not merge-blocking).

YAML param wiring: safety_monitor_node loads config/monitor.yaml (keyed
'safety_monitor:'), arbiter_node loads config/arbiter.yaml (keyed
'arbiter:'), behavior_selector_node loads config/odd.yaml (keyed
'behavior_selector:'), and aeb_guard_node loads config/aeb.yaml (keyed
'aeb_guard:') -- ROS 2 matches a YAML params file's top-level key against the
node's *name*, so every Node(...) action below MUST set name= to that exact
key (see pipeline_carla.launch.py for the same note).
"""
import os

from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node

# Seconds to hold the consumer chain (fault_injector/safety_monitor/
# mode_manager/behavior_selector/arbiter/aeb_guard) after t=0 so
# carla_bridge_node has connected, spawned the ego and started streaming
# /carla/lidar (and /odd_context, /collision_risk) before safety_monitor's
# first liveness tick. Chosen well above the observed ~4-5 s bridge
# connect+spawn latency for CARLA spawn jitter margin; see the module
# docstring for the full rationale. Identical value to pipeline_carla.py --
# the bridge's own connect+spawn latency is unchanged by this pipeline.
_CONSUMER_STARTUP_DELAY_SEC = 8.0


def _resolve_config_dir(start_file: str) -> str:
    """Locate the repo's top-level config/ directory.

    Preferred: this package's own installed share/config copy (CMakeLists
    installs `config/` alongside `launch/`), resolved via ament_index —
    this is the standard, deployment-safe ROS 2 pattern and works whether
    this launch file is read from the source tree or the installed tree.

    Fallback: walk upward from this launch file's own on-disk location
    until a sibling/ancestor 'config' directory turns up. This only helps
    while the install tree still lives under the repo checkout, so it is
    a development-time safety net, not the primary mechanism.
    """
    try:
        from ament_index_python.packages import get_package_share_directory
        candidate = os.path.join(get_package_share_directory('mrm_bringup'), 'config')
        if os.path.isdir(candidate):
            return candidate
    except Exception:
        pass

    here = os.path.dirname(os.path.realpath(start_file))
    for _ in range(10):
        candidate = os.path.join(here, 'config')
        if os.path.isdir(candidate):
            return candidate
        parent = os.path.dirname(here)
        if parent == here:
            break
        here = parent
    raise RuntimeError(
        f'could not locate repo config/ directory (tried ament_index share dir '
        f'for mrm_bringup and an upward search from {start_file})')


_CONFIG_DIR = _resolve_config_dir(__file__)
MONITOR_YAML = os.path.join(_CONFIG_DIR, 'monitor.yaml')
ARBITER_YAML = os.path.join(_CONFIG_DIR, 'arbiter.yaml')
ODD_YAML = os.path.join(_CONFIG_DIR, 'odd.yaml')
AEB_YAML = os.path.join(_CONFIG_DIR, 'aeb.yaml')
for _path in (MONITOR_YAML, ARBITER_YAML, ODD_YAML, AEB_YAML):
    if not os.path.isfile(_path):
        raise RuntimeError(f'expected ROS params file at {_path}')


def _resolve_executable(package: str, executable: str) -> str:
    """Resolve a package's executable to an absolute on-disk path.

    Under `colcon build --merge-install`, ament_cmake executables install to
    the per-package `<prefix>/lib/<package>/<executable>` path that
    launch_ros.actions.Node(package=..., executable=...) resolves via
    ament_index — this works fine for this pipeline's C++ (ament_cmake)
    nodes (fault_injector, safety_monitor, mode_manager, behavior_selector,
    arbiter, aeb_guard). carla_bridge_node, however, is ament_python: its
    console_scripts entry point (from setup.py) installs to the single
    shared `<prefix>/bin/<executable>` under merge-install (all packages
    share one prefix), not a per-package libexec dir, so the standard
    package=/executable= resolution raises "libexec directory ... does not
    exist". Resolve the real path directly so launch_ros doesn't have to
    guess.
    """
    from ament_index_python.packages import get_package_prefix
    prefix = get_package_prefix(package)
    for candidate in (
        os.path.join(prefix, 'lib', package, executable),  # ament_cmake layout
        os.path.join(prefix, 'bin', executable),            # ament_python + merge-install
    ):
        if os.path.isfile(candidate):
            return candidate
    raise RuntimeError(
        f"could not resolve executable '{executable}' for package '{package}' "
        f"under prefix '{prefix}'")


def generate_launch_description() -> LaunchDescription:
    # carla_bridge_node is ament_python (mrm_carla_bridge): under merge-install
    # its console_script lands in the shared <prefix>/bin, so resolve it by
    # path (like mrm_evaluator/mrm_comms_bridge in the other launches). NOTE
    # the executable is 'carla_bridge_node', NOT 'bridge_node' (which belongs
    # to mrm_comms_bridge and would collide) -- see mrm_carla_bridge/setup.py.
    carla_bridge = Node(
        executable=_resolve_executable('mrm_carla_bridge', 'carla_bridge_node'),
        name='mrm_carla_bridge', output='screen')

    # Comms-ONLY stub: publish_lidar=False + publish_cmd=False leave
    # carla_bridge_node as the sole source of /carla/lidar + /cmd_nominal;
    # publish_comms=True keeps the safety_monitor's comms channel healthy.
    comms_stub = Node(
        package='mrm_bringup', executable='synthetic_source_node', name='synthetic_source',
        parameters=[{
            'publish_lidar': False,
            'publish_cmd': False,
            'publish_comms': True,
        }])

    fault_injector = Node(
        package='mrm_fault_injector', executable='fault_injector_node', name='fault_injector')

    # name= MUST be 'safety_monitor' to match config/monitor.yaml's top-level key.
    safety_monitor = Node(
        package='mrm_safety_monitor', executable='safety_monitor_node', name='safety_monitor',
        parameters=[MONITOR_YAML])

    # speed_source='ego_speed' -> vehicle_stopped from REAL /carla/ego_speed.
    mode_manager = Node(
        package='mrm_mode_manager', executable='mode_manager_node', name='mode_manager',
        parameters=[{'speed_source': 'ego_speed'}])

    # name= MUST be 'behavior_selector' to match config/odd.yaml's top-level
    # key. Fuses /ads_mode + /odd_context + odd.yaml's static policy flags
    # into the pure mrm::select_maneuver cascade and publishes /mrm_maneuver.
    behavior_selector = Node(
        package='mrm_behavior', executable='behavior_selector_node', name='behavior_selector',
        parameters=[ODD_YAML])

    # name= MUST be 'arbiter' to match config/arbiter.yaml's top-level key.
    # Publishes /cmd_planned (NOT /cmd) -- aeb_guard is the final gate below.
    arbiter = Node(
        package='mrm_arbiter', executable='arbiter_node', name='arbiter',
        parameters=[ARBITER_YAML])

    # name= MUST be 'aeb_guard' to match config/aeb.yaml's top-level key.
    # THE FINAL GATE ON /cmd: sits between arbiter (/cmd_planned) and
    # carla_bridge_node (/cmd), overriding to a hard brake on its own
    # independent /collision_risk detection regardless of the arbitrated
    # maneuver -- see the module docstring.
    aeb_guard = Node(
        package='mrm_aeb', executable='aeb_guard_node', name='aeb_guard',
        parameters=[AEB_YAML])

    # carla_bridge + comms_stub start at t=0; the whole consumer chain
    # (including the new behavior_selector/arbiter/aeb_guard) waits until the
    # bridge is streaming (see module docstring / _CONSUMER_STARTUP_DELAY_SEC).
    delayed_consumers = TimerAction(
        period=_CONSUMER_STARTUP_DELAY_SEC,
        actions=[
            fault_injector, safety_monitor, mode_manager,
            behavior_selector, arbiter, aeb_guard,
        ])

    return LaunchDescription([
        carla_bridge,
        comms_stub,
        delayed_consumers,
    ])
