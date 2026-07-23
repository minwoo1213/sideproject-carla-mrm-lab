"""MRM Evaluator Node - records episode data and computes evaluation metrics."""
import json
import subprocess
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from mrm_msgs.msg import AdsMode, Health

from mrm_evaluator.metrics import time_to_stop, peak_decel, peak_jerk, mrm_trip_verdict

MODE_NAMES = {0: "NOMINAL", 1: "DEGRADED", 2: "MRM", 3: "MRC", 4: "RECOVERY"}
HEALTH_NAMES = {0: "OK", 1: "SUSPECT", 2: "LOST"}


class EvaluatorNode(Node):
    """Records rosbag2 and computes MRM episode metrics."""

    def __init__(self, **kwargs):
        """Initialize the evaluator node."""
        super().__init__("mrm_evaluator", **kwargs)

        self.declare_parameter("record_bag", True)
        self.declare_parameter("output_dir", "reports")

        # Data buffers: lists of (t, value) tuples
        self.speeds = []
        self.modes = []
        self.healths = []

        # Rosbag2 recording. output_dir is repo/cwd-relative by default
        # ("reports"), matching the .gitignore'd reports/ convention used by
        # the M1 plan's verification (`ls reports/*/report.json`); pass an
        # absolute path via the output_dir parameter to override.
        self.report_dir = Path(self.get_parameter("output_dir").value)
        self.report_dir.mkdir(parents=True, exist_ok=True)
        self.episode_stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.episode_dir = self.report_dir / self.episode_stamp
        self.episode_dir.mkdir(parents=True, exist_ok=True)

        self.bag_process = None
        if self.get_parameter("record_bag").value:
            self._start_rosbag_recording()

        # Subscriptions
        self.create_subscription(Twist, "/cmd", self._on_cmd, qos_profile=10)
        self.create_subscription(
            AdsMode, "/ads_mode", self._on_mode, qos_profile=10
        )
        self.create_subscription(
            Health, "/health", self._on_health, qos_profile=10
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

    def _on_cmd(self, msg: Twist):
        """Record command velocity (speed is linear.x)."""
        t = self.get_clock().now().nanoseconds * 1e-9
        self.speeds.append((t, msg.linear.x))

    def _on_mode(self, msg: AdsMode):
        """Record ADS mode."""
        t = self.get_clock().now().nanoseconds * 1e-9
        mode_name = MODE_NAMES.get(msg.mode, "UNKNOWN")
        self.modes.append((t, mode_name))

    def _on_health(self, msg: Health):
        """Record health state."""
        t = self.get_clock().now().nanoseconds * 1e-9
        health_name = HEALTH_NAMES.get(msg.status, "UNKNOWN")
        self.healths.append((t, health_name))

    def _build_verdict_series(self):
        """Build index-aligned mode/health series for mrm_trip_verdict.

        The mode and health topics don't publish 1:1, so for each mode
        sample we look up the most-recent health sample at-or-before that
        mode sample's timestamp (default "OK" if none seen yet).
        """
        sorted_modes = sorted(self.modes, key=lambda item: item[0])
        sorted_healths = sorted(self.healths, key=lambda item: item[0])

        mode_series = [name for (_, name) in sorted_modes]

        health_series = []
        h_idx = 0
        last_health = "OK"
        for mode_t, _ in sorted_modes:
            while h_idx < len(sorted_healths) and sorted_healths[h_idx][0] <= mode_t:
                last_health = sorted_healths[h_idx][1]
                h_idx += 1
            health_series.append(last_health)

        return mode_series, health_series

    def _compute_and_save_report(self):
        """Compute metrics and save report.json."""
        if not self.speeds:
            self.get_logger().warn("No data collected; skipping report")
            return

        sorted_speeds = sorted(self.speeds, key=lambda item: item[0])
        times_arr = np.array([t for t, _ in sorted_speeds])
        speeds_arr = np.array([v for _, v in sorted_speeds])

        ttl = time_to_stop(times_arr, speeds_arr)
        decel = peak_decel(times_arr, speeds_arr)
        jerk = peak_jerk(times_arr, speeds_arr)

        mode_series, health_series = self._build_verdict_series()
        verdict = mrm_trip_verdict(mode_series, health_series)

        report = {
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
        # rclpy's default SIGINT handler (installed by rclpy.init()) already
        # shuts the context down before this finally block runs when the
        # process is launched under `ros2 launch` and receives SIGINT; a
        # second unconditional rclpy.shutdown() then raises "rcl_shutdown
        # already called" and the process exits non-zero. Guard with
        # rclpy.ok() so a graceful SIGINT-driven exit is truly clean.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
