"""Proves that safety_monitor_node's YAML params file is genuinely applied.

Motivation: safety_monitor_node's declare_parameter(...) defaults happen to
equal config/monitor.yaml's shipped values, so a normal smoke test (node
comes up, publishes /health) cannot distinguish "YAML loaded correctly" from
"YAML silently ignored, node fell back to hardcoded defaults". This test
launches the real safety_monitor_node with a small test-only params file
(params_override_test.yaml) that sets lidar.timeout_sec to an OFF-DEFAULT
value (0.777; both the code default and monitor.yaml's real value are 0.2),
then reads back the node's *live* parameter via its own
get_parameters service (deterministic: no sleeps/timing assumptions beyond
the standard bounded wait_for_service/spin_until_future_complete pattern
already used elsewhere in this repo, e.g. mrm_fault_injector's test).

This also confirms which parameter-name form ROS 2 actually honors: the
dotted-key form ('lidar.timeout_sec: 0.777', a literal parameter name, as
opposed to a nested YAML mapping 'lidar:\n  timeout_sec: 0.777') -- which is
the form both config/monitor.yaml and safety_monitor_node's
declare_parameter() calls already use.
"""
import os
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node

_TEST_PARAMS_YAML = os.path.join(
    os.path.dirname(os.path.realpath(__file__)), 'params_override_test.yaml')

_OFF_DEFAULT_TIMEOUT_SEC = 0.777


def generate_test_description():
    # name= MUST be 'safety_monitor' to match params_override_test.yaml's
    # top-level key (same requirement as production launch wiring for
    # config/monitor.yaml, documented in pipeline_synthetic.launch.py).
    safety_monitor_node = launch_ros.actions.Node(
        package='mrm_safety_monitor',
        executable='safety_monitor_node',
        name='safety_monitor',
        parameters=[_TEST_PARAMS_YAML],
    )
    return launch.LaunchDescription([
        safety_monitor_node,
        launch_testing.actions.ReadyToTest(),
    ])


class TestMonitorYamlParamsLoad(unittest.TestCase):
    """Active test: runs while safety_monitor_node is alive."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = Node('test_monitor_yaml_params_client')

    def tearDown(self):
        self.node.destroy_node()

    def test_dotted_key_yaml_param_overrides_default(self):
        client = self.node.create_client(
            GetParameters, '/safety_monitor/get_parameters')
        service_ready = client.wait_for_service(timeout_sec=10.0)
        self.assertTrue(
            service_ready,
            'safety_monitor/get_parameters service did not appear in time')

        request = GetParameters.Request()
        request.names = ['lidar.timeout_sec']
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)

        result = future.result()
        self.assertIsNotNone(result, 'get_parameters call did not complete')
        self.assertEqual(len(result.values), 1)
        self.assertEqual(
            result.values[0].type, ParameterType.PARAMETER_DOUBLE,
            'lidar.timeout_sec did not come back as a double parameter')
        live_value = result.values[0].double_value
        self.assertAlmostEqual(
            live_value, _OFF_DEFAULT_TIMEOUT_SEC, places=6,
            msg=(
                f'live lidar.timeout_sec is {live_value}, expected the YAML '
                f'override {_OFF_DEFAULT_TIMEOUT_SEC} -- params_override_test.yaml '
                'was not applied (node fell back to its declare_parameter default '
                'of 0.2 instead)'))


@launch_testing.post_shutdown_test()
class TestMonitorProcessExit(unittest.TestCase):
    """Runs after safety_monitor_node process has been shut down."""

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
