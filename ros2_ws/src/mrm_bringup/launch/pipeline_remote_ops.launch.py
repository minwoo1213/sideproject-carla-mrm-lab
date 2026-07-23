"""Bring up the MRM safety pipeline wired to the REAL remote-ops chain (M2
capstone), instead of the synthetic comms stub used by pipeline_synthetic.py.

Topic/process chain for this launch:

  synthetic_source --/carla/lidar--> fault_injector --/lidar--> safety_monitor
  mock-backend <--TCP/JSON-RPC-- remote-ops-agent --UDS alive pulses--> bridge_node --/comms_heartbeat--> safety_monitor
  safety_monitor --/health--> mode_manager --/ads_mode-->

LiDAR stays on the same synthetic path as M1 (always healthy here -- this
launch is for exercising comms-loss in isolation). Comms health instead
comes from the real Go agent + mock backend (Tasks 1-4) via the real Python
bridge (Task 5).

Why the permanent /inject DROP below is necessary (not optional): unlike
LiDAR, synthetic_source_node's /carla/comms_heartbeat publisher is
unconditional (it is the same node/process this launch already needs for
/carla/lidar, and it has no parameter to disable just the comms timer), and
fault_injector forwards /carla/comms_heartbeat -> /comms_heartbeat unless
told to drop it. Left alone, that synthetic 5Hz stub would keep
/comms_heartbeat "fresh" forever and completely mask the real agent/bridge
chain being exercised here. So this launch reuses the *existing*
fault-injection seam (mrm_msgs/InjectCmd, the same mechanism the M1 e2e test
uses to drop LiDAR) to permanently suppress fault_injector's comms
forwarding path at startup -- making bridge_node structurally the only
possible source of /comms_heartbeat, by construction, not by convention.

YAML param wiring: safety_monitor_node loads config/monitor.yaml, keyed
'safety_monitor:' -- ROS 2 matches a YAML params file's top-level key
against the node's *name*, so the Node(...) action below MUST set
name='safety_monitor' (see pipeline_synthetic.launch.py for the same note).

remote-ops timing/address constants below mirror config/remote_ops.yaml,
which documents them as canonical but is NOT parsed here (it is consumed by
a human synchronizing the two, per that file's own docstring) -- the Go
binaries themselves take CLI flags only, no YAML parsing.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Mirrors config/remote_ops.yaml's remote_ops.* values (Task 6 forwards
# these by hand -- see that file's docstring on why it isn't parsed here).
_BACKEND_ADDR = '127.0.0.1:8799'
_HEARTBEAT_MS = 100
_LEASE_MS = 300
_BASE_BACKOFF_MS = 200
_MAX_BACKOFF_MS = 2000

# mrm_comms_bridge params (see mrm_comms_bridge/bridge_node.py declare_parameter defaults).
_FRESHNESS_TIMEOUT_S = 0.25
_PUBLISH_RATE_HZ = 20.0


def _resolve_config_dir(start_file: str) -> str:
    """Locate the repo's top-level config/ directory.

    Same two-step strategy as pipeline_synthetic.launch.py's helper of the
    same name: prefer this package's installed share/config copy (resolved
    via ament_index, works from source or install tree); fall back to an
    upward filesystem walk from this launch file's own location.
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


def _resolve_executable(package: str, executable: str) -> str:
    """Resolve a package's executable to an absolute on-disk path.

    See pipeline_synthetic.launch.py's helper of the same name for the full
    rationale: under `colcon build --merge-install`, ament_python console-
    script executables (mrm_comms_bridge's bridge_node here, like
    mrm_evaluator's evaluator_node in the synthetic pipeline) install to the
    shared `<prefix>/bin/<executable>` path rather than a per-package
    libexec dir, so plain package=/executable= Node resolution fails.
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


def _resolve_remote_ops_bin(start_file: str, binary_name: str) -> str:
    """Locate a pre-built remote_ops Go binary.

    remote_ops is a plain Go module, not a ROS package, so there is no
    ament_index entry for it: walk upward from this launch file's own
    on-disk location (mirroring _resolve_config_dir's upward-search
    fallback) until a `remote_ops/bin/<binary_name>` file turns up. This
    works whether the launch file is read from the source tree
    (ros2_ws/src/mrm_bringup/launch/...) or the merge-install share tree
    (ros2_ws/install/share/mrm_bringup/launch/...), since both live under
    the same repo checkout as remote_ops/.

    The binaries themselves are assumed pre-built (e.g. by
    test_remote_ops_e2e.py's fixture, or manually via
    `cd remote_ops && go build -o bin/<name> ./cmd/<pkg>`); this function
    only locates them, it never builds them.
    """
    here = os.path.dirname(os.path.realpath(start_file))
    for _ in range(10):
        candidate = os.path.join(here, 'remote_ops', 'bin', binary_name)
        if os.path.isfile(candidate):
            return candidate
        parent = os.path.dirname(here)
        if parent == here:
            break
        here = parent
    raise RuntimeError(
        f"could not locate remote_ops Go binary '{binary_name}' by walking "
        f"upward from {start_file}. Build it first, e.g.: "
        f"(cd remote_ops && $HOME/.local/go/bin/go build -o bin/{binary_name} "
        f"./cmd/{'backend' if binary_name == 'mock-backend' else 'agent'})")


_CONFIG_DIR = _resolve_config_dir(__file__)
MONITOR_YAML = os.path.join(_CONFIG_DIR, 'monitor.yaml')
if not os.path.isfile(MONITOR_YAML):
    raise RuntimeError(f'expected ROS params file at {MONITOR_YAML}')

MOCK_BACKEND_BIN = _resolve_remote_ops_bin(__file__, 'mock-backend')
REMOTE_OPS_AGENT_BIN = _resolve_remote_ops_bin(__file__, 'remote-ops-agent')

# Installed alongside this launch file (CMakeLists installs the whole
# launch/ directory), so it lives next to it in both the source tree and
# the merge-install share tree.
SUPPRESS_SYNTHETIC_COMMS_PY = os.path.join(
    os.path.dirname(os.path.realpath(__file__)), 'suppress_synthetic_comms.py')
if not os.path.isfile(SUPPRESS_SYNTHETIC_COMMS_PY):
    raise RuntimeError(f'expected helper script at {SUPPRESS_SYNTHETIC_COMMS_PY}')


def generate_launch_description() -> LaunchDescription:
    uds_path_arg = DeclareLaunchArgument(
        'uds_path', default_value='/tmp/mrm_remote_ops.sock',
        description=(
            'Unix domain socket the remote-ops agent listens on and '
            'mrm_comms_bridge reads alive pulses from. Override with a '
            'unique path per test run to avoid clashing with another '
            'instance.'))
    uds_path = LaunchConfiguration('uds_path')

    mock_backend = ExecuteProcess(
        cmd=[
            MOCK_BACKEND_BIN,
            '--addr', _BACKEND_ADDR,
            '--heartbeat-ms', str(_HEARTBEAT_MS),
            '--lease-ms', str(_LEASE_MS),
        ],
        name='mock-backend',
        output='screen')

    remote_ops_agent = ExecuteProcess(
        cmd=[
            REMOTE_OPS_AGENT_BIN,
            '--backend-addr', _BACKEND_ADDR,
            '--uds-path', uds_path,
            '--heartbeat-ms', str(_HEARTBEAT_MS),
            '--lease-ms', str(_LEASE_MS),
            '--base-backoff-ms', str(_BASE_BACKOFF_MS),
            '--max-backoff-ms', str(_MAX_BACKOFF_MS),
        ],
        name='remote-ops-agent',
        output='screen')

    synthetic_source = Node(
        package='mrm_bringup', executable='synthetic_source_node', name='synthetic_source')

    fault_injector = Node(
        package='mrm_fault_injector', executable='fault_injector_node', name='fault_injector')

    # One-shot: permanently DROPs fault_injector's comms forwarding path so
    # /comms_heartbeat is only ever populated by bridge_node (see
    # suppress_synthetic_comms.py's docstring and this file's module
    # docstring for why this is required, not optional).
    suppress_synthetic_comms = ExecuteProcess(
        cmd=['python3', SUPPRESS_SYNTHETIC_COMMS_PY],
        name='suppress-synthetic-comms',
        output='screen')

    # name= MUST be 'safety_monitor' to match config/monitor.yaml's top-level key.
    safety_monitor = Node(
        package='mrm_safety_monitor', executable='safety_monitor_node', name='safety_monitor',
        parameters=[MONITOR_YAML])

    mode_manager = Node(
        package='mrm_mode_manager', executable='mode_manager_node', name='mode_manager')

    bridge_node = Node(
        executable=_resolve_executable('mrm_comms_bridge', 'bridge_node'),
        name='mrm_comms_bridge',
        parameters=[{
            'uds_path': uds_path,
            'freshness_timeout_s': _FRESHNESS_TIMEOUT_S,
            'publish_rate_hz': _PUBLISH_RATE_HZ,
        }])

    return LaunchDescription([
        uds_path_arg,
        mock_backend,
        remote_ops_agent,
        synthetic_source,
        fault_injector,
        suppress_synthetic_comms,
        safety_monitor,
        mode_manager,
        bridge_node,
    ])
