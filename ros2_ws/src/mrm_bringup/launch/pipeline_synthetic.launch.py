"""Bring up the full synthetic MRM safety pipeline (M1 capstone).

Topic chain (see docs/superpowers/plans/2026-07-22-m1-safety-pipeline.md):
  synthetic_source -> fault_injector -> safety_monitor -> mode_manager -> arbiter -> evaluator

arbiter->/cmd wiring: arbiter_node publishes /cmd_planned (the behavior pipeline,
pipeline_behavior.py, inserts an aeb_guard between the arbiter and /cmd). This M1
pipeline has no aeb_guard, and its evaluator + mode_manager (speed_source='cmd')
consume /cmd directly, so the arbiter Node below remaps /cmd_planned -> /cmd to
keep that direct wiring intact -- without it /cmd has no publisher, the
evaluator's /cmd buffer stays empty, and _compute_and_save_report produces no
report. There is no behavior_selector here either, so /mrm_maneuver has no
publisher and the arbiter's staleness guard selects PROMPT_STOP whenever the mode
is non-nominal (the MRM=brake-to-stop behavior predating the behavior split).

YAML param wiring:
  - safety_monitor_node loads config/monitor.yaml, keyed 'safety_monitor:'
  - arbiter_node loads config/arbiter.yaml, keyed 'arbiter:'
  ROS 2 matches a YAML params file's top-level key against the node's
  *name*, so both Node(...) actions below MUST set name= to the matching
  key ('safety_monitor', 'arbiter') or the params silently fall back to
  each node's declare_parameter(...) defaults instead of the YAML values.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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
    record_bag_arg = DeclareLaunchArgument(
        'record_bag', default_value='true',
        description='Whether the evaluator records a rosbag2 + report.json for the episode.')

    synthetic_source = Node(
        package='mrm_bringup', executable='synthetic_source_node', name='synthetic_source')

    fault_injector = Node(
        package='mrm_fault_injector', executable='fault_injector_node', name='fault_injector')

    # name= MUST be 'safety_monitor' to match config/monitor.yaml's top-level key.
    safety_monitor = Node(
        package='mrm_safety_monitor', executable='safety_monitor_node', name='safety_monitor',
        parameters=[MONITOR_YAML])

    mode_manager = Node(
        package='mrm_mode_manager', executable='mode_manager_node', name='mode_manager')

    # name= MUST be 'arbiter' to match config/arbiter.yaml's top-level key.
    # arbiter_node publishes /cmd_planned; remap it to /cmd here so the
    # evaluator + mode_manager (speed_source='cmd') see the arbiter's output on
    # the /cmd they consume (the behavior pipeline's aeb_guard is absent here).
    # See the module docstring for why this remap is load-bearing for M1.
    arbiter = Node(
        package='mrm_arbiter', executable='arbiter_node', name='arbiter',
        parameters=[ARBITER_YAML],
        remappings=[('/cmd_planned', '/cmd')])

    evaluator = Node(
        executable=_resolve_executable('mrm_evaluator', 'evaluator_node'), name='mrm_evaluator',
        parameters=[{
            'record_bag': ParameterValue(LaunchConfiguration('record_bag'), value_type=bool),
        }])

    return LaunchDescription([
        record_bag_arg,
        synthetic_source,
        fault_injector,
        safety_monitor,
        mode_manager,
        arbiter,
        evaluator,
    ])
