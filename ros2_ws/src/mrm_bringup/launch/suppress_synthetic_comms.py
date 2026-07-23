#!/usr/bin/env python3
"""One-shot helper: permanently drop fault_injector's synthetic comms path.

Run by pipeline_remote_ops.launch.py as a plain ExecuteProcess (not a
launch_ros Node, since it isn't a long-lived part of the pipeline): waits
for at least one subscriber to match this process's /inject publisher
(i.e. fault_injector_node has come up and subscribed), then publishes an
InjectCmd{target: "comms", action: DROP} a few times for QoS margin, then
exits.

Why this exists: synthetic_source_node's /carla/comms_heartbeat publisher
is unconditional (same node this pipeline needs for /carla/lidar, no
parameter to disable just the comms timer), and fault_injector forwards
/carla/comms_heartbeat -> /comms_heartbeat unless told to drop it. Left
alone, that synthetic stub would keep /comms_heartbeat "fresh" forever and
mask the real remote-ops agent/bridge chain this pipeline exists to
exercise. fault_injector's drop state is sticky (set once, never expires
without an explicit NONE), so a single successful DROP here is enough for
the pipeline's entire lifetime.

This script deliberately exits non-zero (rather than silently succeeding)
if no subscriber ever appears, since a silently-lost drop command would
reintroduce exactly the masking bug this script exists to prevent.
"""
import sys
import time

import rclpy
from rclpy.node import Node

from mrm_msgs.msg import InjectCmd

_SUBSCRIBER_MATCH_TIMEOUT_S = 10.0
_PUBLISH_REPEATS = 3
_PUBLISH_SPACING_S = 0.1


def main() -> int:
    rclpy.init()
    node = Node('suppress_synthetic_comms')
    pub = node.create_publisher(InjectCmd, '/inject', 10)

    deadline = time.time() + _SUBSCRIBER_MATCH_TIMEOUT_S
    while time.time() < deadline and pub.get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.1)

    if pub.get_subscription_count() == 0:
        node.get_logger().error(
            'no /inject subscriber (fault_injector) matched within '
            f'{_SUBSCRIBER_MATCH_TIMEOUT_S}s -- synthetic comms stub was '
            'NOT suppressed; /comms_heartbeat may still be fed by the '
            'synthetic source instead of only the real bridge')
        node.destroy_node()
        rclpy.shutdown()
        return 1

    msg = InjectCmd()
    msg.target = 'comms'
    msg.action = InjectCmd.DROP
    for _ in range(_PUBLISH_REPEATS):
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=_PUBLISH_SPACING_S)

    node.get_logger().info('suppressed synthetic /carla/comms_heartbeat forwarding (DROP sent)')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
