"""Bring up the MRM safety pipeline wired to the REAL CARLA bridge (M3 capstone),
instead of the fully synthetic source used by pipeline_synthetic.py.

Topic/process chain for this launch:

  carla_bridge_node --/carla/lidar--> fault_injector --/lidar--> safety_monitor
  synthetic_source  --/carla/comms_heartbeat--> fault_injector --/comms_heartbeat--> safety_monitor
  safety_monitor --/health--> mode_manager --/ads_mode--> arbiter --/cmd_planned(:=/cmd)--> carla_bridge_node
  carla_bridge_node --/carla/ego_speed--> mode_manager (REAL ego speed -> vehicle_stopped)
  carla_bridge_node --/cmd_nominal--> arbiter

carla_bridge_node owns the CARLA synchronous tick: it publishes /carla/lidar,
/carla/ego_speed and /cmd_nominal, and subscribes /ads_mode and /cmd. The CARLA
server itself is started separately via carla/docker-compose.yml -- this launch
assumes the RPC port (2000) is already up + healthy.

synthetic_source runs here as a comms-ONLY stub (publish_lidar=False,
publish_cmd=False, publish_comms=True): its /carla/lidar and /cmd_nominal
publishers/timers are never created, so carla_bridge_node is structurally the
only source of those two topics, while synthetic_source keeps the monitor's
comms channel healthy without needing the full remote-ops stack.

mode_manager runs with speed_source='ego_speed' so vehicle_stopped is computed
from the REAL simulated ego speed on /carla/ego_speed (its fail-safe "no speed
sample -> NOT stopped" gate is preserved), rather than from the /cmd Twist used
by the synthetic + remote-ops pipelines (speed_source='cmd', the default).

arbiter->/cmd wiring: arbiter_node publishes /cmd_planned (pipeline_behavior.py
inserts an aeb_guard between the arbiter and /cmd). This M3 pipeline has no
aeb_guard and carla_bridge_node consumes /cmd directly, so the arbiter Node
below remaps /cmd_planned -> /cmd -- without it /cmd has no publisher and the
bridge full-brakes on its own default instead of following the arbiter's
jerk-limited stop ramp. With no behavior_selector here, /mrm_maneuver has no
publisher and the arbiter's staleness guard selects PROMPT_STOP whenever the
mode is non-nominal (the stop ramp this pipeline demonstrates on LiDAR loss).

No evaluator is wired here: this launch targets the CARLA LiDAR/ego-speed e2e,
not rosbag episode scoring.

Startup ordering (why the consumer chain is delayed): carla_bridge_node needs a
few seconds to connect to the simulator, spawn the ego and start its 20 Hz tick
before its FIRST /carla/lidar frame appears (~4-5 s observed). safety_monitor,
by contrast, seeds last-seen at construction and trips SENSOR-LOST after only
~0.6 s (lidar.timeout_sec 0.2 x 3 misses) without /lidar. Because the mode FSM
COMMITS on MRM (never reverts on recovery) and latches terminal MRC once the ego
is stopped, that startup-only false SENSOR-LOST would permanently pin the
pipeline in MRC even though lidar flows fine afterward. So the whole consumer
chain (fault_injector, safety_monitor, mode_manager, arbiter) is wrapped in a
TimerAction: it starts only after the bridge is already streaming, so the
monitor's first tick sees fresh lidar. The synthetic + remote-ops pipelines do
NOT need this because synthetic_source publishes /carla/lidar from t~=0. The
bridge and the comms stub start at t=0; only the consumers wait.

Known limitation (fixed wall-clock gate): _CONSUMER_STARTUP_DELAY_SEC is a
wall-clock startup gate, not a topic-readiness gate, so the safety monitor is
deliberately OFFLINE for the first ~8 s of every run, and the margin is tuned
for this host -- a much slower host / CI runner could still have the bridge not
yet streaming when the timer fires, re-opening the startup false-trip window.
The e2e's _await_nominal_precondition guards against that by failing fast on a
startup MRM/MRC false-trip. Follow-up (not merge-blocking): replace the fixed
timer with a real readiness gate -- start the consumer chain once /carla/lidar
has a publisher (or after N frames) via an event handler / wait-for-topic
action -- so the delay adapts to the actual bridge connect+spawn latency.

YAML param wiring: safety_monitor_node loads config/monitor.yaml, keyed
'safety_monitor:', and arbiter_node loads config/arbiter.yaml, keyed 'arbiter:'
-- ROS 2 matches a YAML params file's top-level key against the node's *name*,
so the Node(...) actions below MUST set name='safety_monitor' / name='arbiter'
(see pipeline_synthetic.launch.py for the same note).
"""
import os

from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node

# Seconds to hold the consumer chain (fault_injector/safety_monitor/mode_manager/
# arbiter) after t=0 so carla_bridge_node has connected, spawned the ego and
# started streaming /carla/lidar before safety_monitor's first liveness tick.
# Chosen well above the observed ~4-5 s bridge connect+spawn latency for CARLA
# spawn jitter margin; see the module docstring for the full rationale.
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
for _path in (MONITOR_YAML, ARBITER_YAML):
    if not os.path.isfile(_path):
        raise RuntimeError(f'expected ROS params file at {_path}')


def _resolve_executable(package: str, executable: str) -> str:
    """Resolve a package's executable to an absolute on-disk path.

    Under `colcon build --merge-install`, ament_cmake executables install to
    the per-package `<prefix>/lib/<package>/<executable>` path that
    launch_ros.actions.Node(package=..., executable=...) resolves via
    ament_index — this works fine for this pipeline's 5 C++ (ament_cmake)
    nodes. mrm_evaluator, however, is ament_python: its console_scripts
    entry point (from setup.py) installs to the single shared
    `<prefix>/bin/<executable>` under merge-install (all packages share one
    prefix), not a per-package libexec dir, so the standard package=/
    executable= resolution raises "libexec directory ... does not exist".
    Resolve the real path directly so launch_ros doesn't have to guess.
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
    # its console_script lands in the shared <prefix>/bin, so resolve it by path
    # (like mrm_evaluator/mrm_comms_bridge in the other launches). NOTE the
    # executable is 'carla_bridge_node', NOT 'bridge_node' (which belongs to
    # mrm_comms_bridge and would collide) -- see mrm_carla_bridge/setup.py.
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

    # name= MUST be 'arbiter' to match config/arbiter.yaml's top-level key.
    # arbiter_node publishes /cmd_planned; remap it to /cmd here so
    # carla_bridge_node receives the arbiter's jerk-limited command directly
    # (the behavior pipeline's aeb_guard is absent here). See the module
    # docstring for why this remap is load-bearing for M3.
    arbiter = Node(
        package='mrm_arbiter', executable='arbiter_node', name='arbiter',
        parameters=[ARBITER_YAML],
        remappings=[('/cmd_planned', '/cmd')])

    # carla_bridge + comms_stub start at t=0; the consumer chain waits until the
    # bridge is streaming (see module docstring / _CONSUMER_STARTUP_DELAY_SEC).
    delayed_consumers = TimerAction(
        period=_CONSUMER_STARTUP_DELAY_SEC,
        actions=[fault_injector, safety_monitor, mode_manager, arbiter])

    return LaunchDescription([
        carla_bridge,
        comms_stub,
        delayed_consumers,
    ])
