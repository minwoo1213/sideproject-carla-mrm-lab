"""Integration test for fault_injector_node.

Launches the real fault_injector_node (via launch_testing) and verifies:
  1. Baseline pass-through: /carla/lidar -> /lidar.
  2. After DROP injected via /inject for target "lidar", subsequent
     /carla/lidar publishes are NOT republished on /lidar.
"""
import os
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy
from ament_index_python.packages import get_package_prefix, PackageNotFoundError
from mrm_msgs.msg import InjectCmd
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


def _resolve_executable(package_name, executable_name):
    """Resolve the absolute path to a built executable.

    Normally launch_ros.actions.Node(package=..., executable=...) resolves the
    executable via ament_index (AMENT_PREFIX_PATH). On this workspace/toolchain
    (colcon-ros 0.5.0 + ament-cmake-core 2.5.6, reproduced even in a throwaway
    single-package workspace) colcon's post-install environment-hook
    regeneration for ament_cmake packages does not include the
    "ament_prefix_path" hook, so AMENT_PREFIX_PATH never picks up local
    workspace packages even after sourcing install/setup.bash. COLCON_PREFIX_PATH
    is populated correctly, so fall back to it and locate the executable
    directly on disk, bypassing ament_index lookup.
    """
    try:
        prefix = get_package_prefix(package_name)
        candidate = os.path.join(prefix, 'lib', package_name, executable_name)
        if os.path.isfile(candidate):
            return candidate
    except PackageNotFoundError:
        pass

    for prefix in os.environ.get('COLCON_PREFIX_PATH', '').split(os.pathsep):
        if not prefix:
            continue
        for candidate in (
            # isolated install layout: install/<pkg>/lib/<pkg>/<exe>
            os.path.join(prefix, package_name, 'lib', package_name, executable_name),
            # merged install layout: install/lib/<pkg>/<exe>
            os.path.join(prefix, 'lib', package_name, executable_name),
        ):
            if os.path.isfile(candidate):
                return candidate

    raise RuntimeError(
        f"Could not resolve executable '{executable_name}' for package "
        f"'{package_name}' via ament_index or COLCON_PREFIX_PATH")


def generate_test_description():
    fault_injector_node = launch_ros.actions.Node(
        executable=_resolve_executable('mrm_fault_injector', 'fault_injector_node'),
        name='fault_injector',
    )
    return launch.LaunchDescription([
        fault_injector_node,
        launch_testing.actions.ReadyToTest(),
    ])


class TestFaultInjectorDrop(unittest.TestCase):
    """Active test: runs while fault_injector_node is alive."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = Node('test_fault_injector_client')
        self.received = []
        self.sub = self.node.create_subscription(
            PointCloud2, '/lidar', lambda m: self.received.append(m), 10)
        self.raw_pub = self.node.create_publisher(PointCloud2, '/carla/lidar', 10)
        self.inject_pub = self.node.create_publisher(InjectCmd, '/inject', 10)

    def tearDown(self):
        self.node.destroy_node()

    def _spin(self, secs):
        end = time.time() + secs
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _wait_for_discovery(self, timeout=10.0):
        """Wait until fault_injector_node has matched all three test topics.

        ReadyToTest() only guarantees the process was launched, not that DDS
        discovery/QoS matching against fault_injector_node has completed. A
        blind publish right after launch is flaky without this wait.
        """
        deadline = time.time() + timeout
        while time.time() < deadline:
            if (self.raw_pub.get_subscription_count() > 0
                    and self.inject_pub.get_subscription_count() > 0
                    and self.sub.get_publisher_count() > 0):
                return True
            self._spin(0.1)
        return False

    def test_drop_blocks_republish(self):
        discovered = self._wait_for_discovery()
        self.assertTrue(
            discovered, 'fault_injector_node did not match test topics in time')

        # Baseline: pass-through republish works.
        self.raw_pub.publish(PointCloud2())
        self._spin(0.5)
        self.assertGreaterEqual(len(self.received), 1, 'baseline pass-through failed')

        # Inject DROP for target "lidar".
        cmd = InjectCmd()
        cmd.target = 'lidar'
        cmd.action = InjectCmd.DROP
        self.inject_pub.publish(cmd)
        self._spin(0.3)

        before = len(self.received)
        self.raw_pub.publish(PointCloud2())
        self._spin(0.5)
        self.assertEqual(
            len(self.received), before, 'message republished despite active DROP')


@launch_testing.post_shutdown_test()
class TestFaultInjectorProcessExit(unittest.TestCase):
    """Runs after fault_injector_node process has been shut down."""

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
