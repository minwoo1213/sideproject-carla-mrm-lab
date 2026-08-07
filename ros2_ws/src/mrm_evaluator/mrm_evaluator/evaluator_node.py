"""MRM Evaluator Node - records episode data and computes evaluation metrics."""
import json
import subprocess
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from mrm_msgs.msg import AdsMode, CollisionRisk, Health, MrmManeuver, OddContext

from mrm_evaluator.metrics import (
    time_to_stop, peak_decel, peak_jerk, mrm_trip_verdict,
    stop_location, junction_cleared, maneuver_sequence, aeb_activations,
    maneuver_verdict, aeb_false_positive_count, obstacle_class_histogram,
)

MODE_NAMES = {0: "NOMINAL", 1: "DEGRADED", 2: "MRM", 3: "MRC", 4: "RECOVERY"}
HEALTH_NAMES = {0: "OK", 1: "SUSPECT", 2: "LOST"}
MANEUVER_NAMES = {
    0: "NONE", 1: "PROMPT_STOP", 2: "DEFERRED_TO_SAFE_POINT",
    3: "CLEAR_CONFLICT_ZONE", 4: "EMERGENCY_STOP", 5: "LIMP_TO_SAFE_EXIT",
    6: "CREEP_TO_SHOULDER_EDGE", 7: "REDUCED_SPEED_CONTINUE",
}
# Mirrors mrm_msgs/CollisionRisk's CLASS_* constants (0..3).
OBSTACLE_CLASS_NAMES = {0: "UNKNOWN", 1: "VEHICLE", 2: "VRU", 3: "STATIC"}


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
        # Behavior-layer buffers (only populated when pipeline_behavior wires
        # behavior_selector/aeb_guard; empty otherwise -> metrics degrade
        # gracefully, see _compute_and_save_report).
        self.cmd_planned = []      # (t, linear.x)
        self.odd_contexts = []     # (t, in_junction, dist_to_safe_stop_m)
        self.maneuvers = []        # (t, maneuver_name)
        self.collision_risks = []  # (t, obstacle_present, obstacle_class, closing_speed_mps)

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
        # Behavior-layer topics (pipeline_behavior only; simply never fire on
        # other pipelines, leaving the buffers above empty).
        self.create_subscription(
            Twist, "/cmd_planned", self._on_cmd_planned, qos_profile=10
        )
        self.create_subscription(
            OddContext, "/odd_context", self._on_odd_context, qos_profile=10
        )
        self.create_subscription(
            MrmManeuver, "/mrm_maneuver", self._on_maneuver, qos_profile=10
        )
        self.create_subscription(
            CollisionRisk, "/collision_risk", self._on_collision_risk, qos_profile=10
        )

        self.get_logger().info(f"Evaluator initialized. Reports: {self.episode_dir}")

    def _start_rosbag_recording(self):
        """Start recording a rosbag2."""
        bag_path = str(self.episode_dir / "episode.bag")
        topics = [
            "/cmd", "/ads_mode", "/health", "/lidar", "/comms_heartbeat",
            "/cmd_planned", "/odd_context", "/mrm_maneuver", "/collision_risk",
        ]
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

    def _on_cmd_planned(self, msg: Twist):
        """Record the arbiter's pre-AEB planned command (speed is linear.x)."""
        t = self.get_clock().now().nanoseconds * 1e-9
        self.cmd_planned.append((t, msg.linear.x))

    def _on_odd_context(self, msg: OddContext):
        """Record ODD/road geometry context (in_junction + safe-stop lookahead)."""
        t = self.get_clock().now().nanoseconds * 1e-9
        self.odd_contexts.append((t, bool(msg.in_junction), float(msg.dist_to_safe_stop_m)))

    def _on_maneuver(self, msg: MrmManeuver):
        """Record the selected MRM maneuver."""
        t = self.get_clock().now().nanoseconds * 1e-9
        maneuver_name = MANEUVER_NAMES.get(msg.maneuver, "UNKNOWN")
        self.maneuvers.append((t, maneuver_name))

    def _on_collision_risk(self, msg: CollisionRisk):
        """Record the independent forward-obstacle collision risk channel,
        including the obstacle-cause fields (Task 5): the classification
        oracle's `obstacle_class` and the bridge's projected
        `closing_speed_mps` (>0 = approaching)."""
        t = self.get_clock().now().nanoseconds * 1e-9
        obstacle_class = OBSTACLE_CLASS_NAMES.get(msg.obstacle_class, "UNKNOWN")
        self.collision_risks.append(
            (t, bool(msg.obstacle_present), obstacle_class, float(msg.closing_speed_mps))
        )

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

    def _mrm_start_time(self, default_time: float) -> float:
        """First timestamp at which `/ads_mode` reported MRM, or
        `default_time` (episode start) if MRM was never entered."""
        sorted_modes = sorted(self.modes, key=lambda item: item[0])
        for t, name in sorted_modes:
            if name == "MRM":
                return t
        return default_time

    def _align_cmd_planned(self):
        """Index-aligned (`/cmd`, `/cmd_planned`) arrays for `aeb_activations`:
        for each `/cmd` sample, the most-recently-seen `/cmd_planned` value
        at/before that time (0.0 default if none seen yet) -- mirrors
        `_build_verdict_series`'s mode/health alignment.
        """
        sorted_cmd = sorted(self.speeds, key=lambda item: item[0])
        sorted_planned = sorted(self.cmd_planned, key=lambda item: item[0])

        cmd_arr = np.array([v for _, v in sorted_cmd])

        planned_vals = []
        p_idx = 0
        last_planned = 0.0
        for cmd_t, _ in sorted_cmd:
            while p_idx < len(sorted_planned) and sorted_planned[p_idx][0] <= cmd_t:
                last_planned = sorted_planned[p_idx][1]
                p_idx += 1
            planned_vals.append(last_planned)

        return cmd_arr, np.array(planned_vals)

    def _align_cmd_planned_collision(self):
        """Index-aligned (`cmd`, `cmd_planned`, `closing_speed_mps`) records
        for `aeb_false_positive_count` (Task 5): for each `/cmd` sample, the
        most-recently-seen `/cmd_planned` value and `/collision_risk`
        `closing_speed_mps` at/before that time (0.0 default if none seen
        yet -- mirrors `_align_cmd_planned`'s alignment style and the
        message field's own float default).
        """
        sorted_cmd = sorted(self.speeds, key=lambda item: item[0])
        sorted_planned = sorted(self.cmd_planned, key=lambda item: item[0])
        sorted_risk = sorted(self.collision_risks, key=lambda item: item[0])

        p_idx = 0
        r_idx = 0
        last_planned = 0.0
        last_closing = 0.0
        records = []
        for cmd_t, cmd_v in sorted_cmd:
            while p_idx < len(sorted_planned) and sorted_planned[p_idx][0] <= cmd_t:
                last_planned = sorted_planned[p_idx][1]
                p_idx += 1
            while r_idx < len(sorted_risk) and sorted_risk[r_idx][0] <= cmd_t:
                last_closing = sorted_risk[r_idx][3]
                r_idx += 1
            records.append({
                "cmd": cmd_v,
                "cmd_planned": last_planned,
                "closing_speed_mps": last_closing,
            })
        return records

    def _obstacle_records(self):
        """Raw `/collision_risk` samples as records for
        `obstacle_class_histogram` (Task 5) -- one per received sample, not
        index-aligned to anything else."""
        sorted_risk = sorted(self.collision_risks, key=lambda item: item[0])
        return [
            {"obstacle_present": present, "obstacle_class": obstacle_class}
            for _, present, obstacle_class, _ in sorted_risk
        ]

    def _build_behavior_report(self, times_arr, stop_time):
        """Compute the `behavior` block for report.json (Task 10): stop
        location, whether a junction was cleared before stopping, the
        maneuver transition history, AEB gate override count, and the
        maneuver-appropriateness verdict. Degrades gracefully to empty/None
        defaults on pipelines that don't wire the behavior layer (no
        `/odd_context` / `/mrm_maneuver` / `/cmd_planned` -> empty buffers).
        """
        sorted_odd = sorted(self.odd_contexts, key=lambda item: item[0])
        odd_times = np.array([t for t, _, _ in sorted_odd])
        odd_in_junction = np.array([j for _, j, _ in sorted_odd])
        odd_dist_safe = np.array([d for _, _, d in sorted_odd])

        if np.isnan(stop_time):
            # Never came to a stop: stop-location/junction-cleared/verdict
            # are not meaningful.
            location = None
            cleared = False
        else:
            location = stop_location(odd_times, odd_in_junction, odd_dist_safe, stop_time)
            mrm_start = self._mrm_start_time(default_time=float(times_arr[0]))
            cleared = junction_cleared(odd_times, odd_in_junction, mrm_start, stop_time)

        maneuver_names = [
            name for _, name in sorted(self.maneuvers, key=lambda item: item[0])
        ]
        sequence = maneuver_sequence(maneuver_names)

        cmd_arr, planned_arr = self._align_cmd_planned()
        aeb_count = aeb_activations(cmd_arr, planned_arr)

        collision_records = self._align_cmd_planned_collision()
        aeb_false_positives = aeb_false_positive_count(collision_records)
        class_histogram = obstacle_class_histogram(self._obstacle_records())

        return {
            "stop_location": location,
            "junction_cleared": cleared,
            "maneuver_sequence": sequence,
            "aeb_activations": aeb_count,
            "maneuver_verdict": maneuver_verdict(location) if location is not None else None,
            "obstacle": {
                "class_histogram": class_histogram,
                "aeb_false_positives": aeb_false_positives,
            },
        }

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

        behavior = self._build_behavior_report(times_arr, ttl)

        report = {
            "time_to_stop": float(ttl) if not np.isnan(ttl) else None,
            "peak_decel": float(decel),
            "peak_jerk": float(jerk),
            "verdict": verdict,
            "behavior": behavior,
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
