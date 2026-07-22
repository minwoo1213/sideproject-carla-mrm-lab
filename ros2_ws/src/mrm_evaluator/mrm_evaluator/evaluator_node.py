"""MRM Evaluator Node - records episode data and computes evaluation metrics."""
import json
import os
import subprocess
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import TwistStamped

from mrm_evaluator.metrics import time_to_stop, peak_decel, peak_jerk, mrm_trip_verdict


class EvaluatorNode(Node):
    """Records rosbag2 and computes MRM episode metrics."""

    def __init__(self):
        """Initialize the evaluator node."""
        super().__init__("mrm_evaluator")

        # Data buffers
        self.times = []
        self.speeds = []
        self.modes = []
        self.health_states = []

        # Rosbag2 recording
        self.report_dir = Path.home() / "mrm_reports"
        self.report_dir.mkdir(parents=True, exist_ok=True)
        self.episode_stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.episode_dir = self.report_dir / self.episode_stamp
        self.episode_dir.mkdir(parents=True, exist_ok=True)

        self.bag_process = None
        self._start_rosbag_recording()

        # Subscriptions
        self.create_subscription(
            TwistStamped, "/cmd", self._on_cmd, qos_profile_sensor_data=1
        )
        self.create_subscription(
            String, "/ads_mode", self._on_mode, qos_profile_sensor_data=1
        )
        self.create_subscription(
            String, "/health", self._on_health, qos_profile_sensor_data=1
        )

        self.get_logger().info(f"Evaluator initialized. Reports: {self.episode_dir}")

    def _start_rosbag_recording(self):
        """Start recording a rosbag2."""
        bag_path = str(self.episode_dir / "episode.bag")
        topics = ["/cmd", "/ads_mode", "/health", "/lidar", "/comms_heartbeat"]
        cmd = ["ros2", "bag", "record", "-o", bag_path] + topics
        try:
            self.bag_process = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE
            )
            self.get_logger().info(f"Started rosbag2 recording: {bag_path}")
        except Exception as e:
            self.get_logger().error(f"Failed to start rosbag2: {e}")

    def _on_cmd(self, msg: TwistStamped):
        """Record command velocity (speed is linear.x)."""
        t = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        speed = msg.twist.linear.x
        self.times.append(t)
        self.speeds.append(speed)

    def _on_mode(self, msg: String):
        """Record ADS mode."""
        t = self.get_clock().now().nanoseconds / 1e9
        self.modes.append(msg.data)

    def _on_health(self, msg: String):
        """Record health state."""
        t = self.get_clock().now().nanoseconds / 1e9
        self.health_states.append(msg.data)

    def _compute_and_save_report(self):
        """Compute metrics and save report.json."""
        if not self.times or not self.speeds:
            self.get_logger().warn("No data collected; skipping report")
            return

        times_arr = np.array(self.times)
        speeds_arr = np.array(self.speeds)

        ttl = time_to_stop(times_arr, speeds_arr)
        decel = peak_decel(times_arr, speeds_arr)
        jerk = peak_jerk(times_arr, speeds_arr)
        verdict = mrm_trip_verdict(self.modes, self.health_states)

        report = {
            "episode": self.episode_stamp,
            "time_to_stop": float(ttl) if not np.isnan(ttl) else None,
            "peak_decel": float(decel),
            "peak_jerk": float(jerk),
            "verdict": verdict,
        }

        report_path = self.episode_dir / "report.json"
        with open(report_path, "w") as f:
            json.dump(report, f, indent=2)

        self.get_logger().info(f"Report saved: {report_path}")
        self.get_logger().info(f"Metrics: ttl={ttl:.3f}s, decel={decel:.3f}m/s^2, jerk={jerk:.3f}m/s^3, verdict={verdict}")

    def destroy_node(self):
        """Cleanup on shutdown."""
        self._compute_and_save_report()

        if self.bag_process:
            self.bag_process.terminate()
            try:
                self.bag_process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.bag_process.kill()
            self.get_logger().info("Rosbag2 recording stopped")

        super().destroy_node()


def main(args=None):
    """Entry point for the evaluator node."""
    rclpy.init(args=args)
    node = EvaluatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
