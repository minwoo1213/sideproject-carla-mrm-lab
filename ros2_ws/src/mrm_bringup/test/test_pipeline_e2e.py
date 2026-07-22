"""End-to-end integration test for the synthetic MRM safety pipeline.

Brings up the *real* pipeline_synthetic.launch.py (all 6 nodes: synthetic
source, fault injector, safety monitor, mode manager, arbiter, evaluator;
same YAML param wiring as production) via launch_testing, then proves the
LiDAR-loss scenario drives the published /ads_mode timeline
NOMINAL -> MRM. This is the M1 capstone gate.
"""
import os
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


def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory('mrm_bringup'), 'launch', 'pipeline_synthetic.launch.py')
    assert os.path.isfile(launch_file), f'pipeline launch file not found at {launch_file}'

    pipeline = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(launch_file),
        # Disable rosbag2 recording for this test: it spawns an external
        # `ros2 bag record` subprocess whose start/stop timing is unrelated
        # to (and would only slow/flake) this test's mode-timeline assertion.
        # Production `ros2 launch` runs keep the default record_bag:=true.
        launch_arguments={'record_bag': 'false'}.items())

    return launch.LaunchDescription([
        pipeline,
        launch_testing.actions.ReadyToTest(),
    ])


class TestPipelineE2E(unittest.TestCase):
    """Active test: runs while the real pipeline processes are alive."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = Node('e2e_test')
        self.modes = []
        self.node.create_subscription(
            AdsMode, '/ads_mode', lambda m: self.modes.append(m.mode), 10)
        self.inject_pub = self.node.create_publisher(InjectCmd, '/inject', 10)

    def tearDown(self):
        self.node.destroy_node()

    def _spin(self, secs):
        end = time.time() + secs
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _wait_for_discovery(self, timeout=15.0):
        """Wait until this test node has matched /ads_mode and /inject.

        ReadyToTest() only guarantees the processes were launched, not that
        DDS discovery across 6 separate processes has completed. A blind
        publish/assert right after launch is flaky without this wait.
        """
        deadline = time.time() + timeout
        while time.time() < deadline:
            if (self.inject_pub.get_subscription_count() > 0
                    and self.node.count_publishers('/ads_mode') > 0):
                return True
            self._spin(0.1)
        return False

    def test_lidar_loss_drives_nominal_to_mrm(self):
        discovered = self._wait_for_discovery()
        self.assertTrue(discovered, 'pipeline nodes did not come up / match topics in time')

        # Settle: with all synthetic sources healthy, expect NOMINAL.
        self._spin(1.0)
        self.assertIn(AdsMode.NOMINAL, self.modes, 'pipeline never reported NOMINAL')

        # Inject a LiDAR DROP; after the monitor's timeout+debounce, the
        # mode manager must commit to MRM (MRM-commit rule, Task 3).
        cmd = InjectCmd()
        cmd.target = 'lidar'
        cmd.action = InjectCmd.DROP
        self.inject_pub.publish(cmd)

        self._spin(2.0)
        self.assertIn(AdsMode.MRM, self.modes, 'pipeline never reported MRM after LiDAR loss')


@launch_testing.post_shutdown_test()
class TestPipelineProcessExit(unittest.TestCase):
    """Runs after all pipeline processes have been shut down."""

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
