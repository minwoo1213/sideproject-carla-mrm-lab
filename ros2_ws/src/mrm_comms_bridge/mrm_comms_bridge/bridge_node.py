"""ROS2 node: bridges the Go remote-ops agent's UDS alive-pulse stream to
`/comms_heartbeat` (mrm_msgs/Heartbeat).

This bridge is the ONLY path from the Go agent's world into ROS2. The
agent is a Unix-domain-socket SERVER that emits newline-delimited JSON
`{"type":"alive","seq":N,"ts_ns":N}` pulses at ~10 Hz *only* while its
backend session is genuinely alive; link-down means silence (no pulses),
never an explicit "down" message. This node is a thin plumbing layer: all
the fail-safe judgment (fresh vs. stale) lives in the pure `FreshnessGate`
(see freshness.py), unit-tested without ROS.

Fail-safe contract: `/comms_heartbeat` is published if and only if a valid
`alive` pulse was received within `freshness_timeout_s`. Every other
situation -- UDS path missing, connect refused, socket dropped mid-stream,
a malformed JSON line, a non-"alive" message, or no pulse ever seen --
results in NO publish. There is no code path that publishes without a
fresh pulse.
"""
import json
import socket
import threading
import time
from typing import Optional

import rclpy
from rclpy.node import Node

from mrm_msgs.msg import Heartbeat

from mrm_comms_bridge.freshness import FreshnessGate

# How long the reader thread waits between reconnect attempts when the UDS
# is absent or refuses the connection (agent not running / restarting).
RECONNECT_DELAY_S = 0.5

# recv()/connect() timeout: bounds how long the reader thread can block on
# a single socket op, so it periodically re-checks the stop event and
# destroy_node()'s thread join is bounded.
SOCKET_TIMEOUT_S = 1.0

# How long destroy_node() waits for the reader thread to exit before giving
# up (it is a daemon thread, so the process can still exit cleanly even if
# this timeout is hit).
THREAD_JOIN_TIMEOUT_S = 2.0


class CommsBridgeNode(Node):
    """Republishes UDS alive pulses as `/comms_heartbeat`, gated by freshness."""

    def __init__(self, **kwargs):
        """Declare parameters, start the publisher, timer, and reader thread."""
        super().__init__("mrm_comms_bridge", **kwargs)

        self.declare_parameter("uds_path", "/tmp/mrm_remote_ops.sock")
        self.declare_parameter("freshness_timeout_s", 0.25)
        self.declare_parameter("publish_rate_hz", 20.0)

        self._uds_path = self.get_parameter("uds_path").value
        timeout_s = float(self.get_parameter("freshness_timeout_s").value)
        rate_hz = float(self.get_parameter("publish_rate_hz").value)

        self._gate = FreshnessGate(timeout_s)
        self._pub = self.create_publisher(Heartbeat, "/comms_heartbeat", 10)
        self._seq = 0

        # last_pulse_s is written by the reader thread and read by the ROS
        # timer callback (on the executor thread) -- guarded by a lock
        # since ROS timers and background threads run concurrently.
        self._last_pulse_lock = threading.Lock()
        self._last_pulse_s: Optional[float] = None

        self._stop_event = threading.Event()
        self._reader_thread = threading.Thread(
            target=self._reader_loop, name="uds-alive-reader", daemon=True
        )
        self._reader_thread.start()

        self._timer = self.create_timer(1.0 / rate_hz, self._on_timer)

        self.get_logger().info(
            f"mrm_comms_bridge started: uds_path={self._uds_path} "
            f"freshness_timeout_s={timeout_s} publish_rate_hz={rate_hz}"
        )

    def _now_s(self) -> float:
        """Current time in seconds, using monotonic clock (sim-time-safe).

        Uses time.monotonic() instead of ROS clock to ensure freshness gate
        works correctly even when use_sim_time:=true and simulation is paused.
        """
        return time.monotonic()

    def _on_timer(self):
        """Publish a Heartbeat iff the freshness gate says the pulse is fresh.

        This is the single call site that can publish `/comms_heartbeat`.
        If the gate returns False (stale, absent, or never seen), this
        method returns without publishing anything -- silence by design.
        """
        now_s = self._now_s()
        with self._last_pulse_lock:
            last_pulse_s = self._last_pulse_s

        if not self._gate.should_publish(now_s, last_pulse_s):
            return

        msg = Heartbeat()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.seq = self._seq
        self._seq += 1
        self._pub.publish(msg)

    # -- background UDS reader thread -----------------------------------

    def _reader_loop(self):
        """Connect (with retry) and read pulses until told to stop.

        The agent is the UDS *server*; this thread is the *client*. On any
        failure -- socket absent, refused, reset mid-stream, decode error
        -- this loops back to reconnect. `_last_pulse_s` is left untouched
        on failure, so it naturally goes stale and `_on_timer` stops
        publishing; there is no path here that marks a pulse "fresh"
        without having actually parsed a valid `alive` line.
        """
        while not self._stop_event.is_set():
            sock = self._connect_with_retry()
            if sock is None:
                break  # stop_event was set while retrying
            try:
                self._read_pulses(sock)
            finally:
                sock.close()
            # _read_pulses returns on EOF/error/stop; loop back to
            # reconnect unless we're shutting down.

    def _connect_with_retry(self) -> Optional[socket.socket]:
        """Keep trying to connect to the UDS until success or stop requested."""
        while not self._stop_event.is_set():
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            sock.settimeout(SOCKET_TIMEOUT_S)
            try:
                sock.connect(self._uds_path)
            except OSError as exc:
                sock.close()
                self.get_logger().debug(
                    f"UDS connect to {self._uds_path} failed ({exc}); retrying"
                )
                self._stop_event.wait(RECONNECT_DELAY_S)
                continue
            self.get_logger().info(f"connected to UDS {self._uds_path}")
            return sock
        return None

    def _read_pulses(self, sock: socket.socket):
        """Read newline-delimited JSON lines from sock until disconnect/error/stop."""
        buf = b""
        while not self._stop_event.is_set():
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                continue  # no data yet; re-check stop_event and keep waiting
            except OSError as exc:
                self.get_logger().debug(f"UDS read error ({exc}); reconnecting")
                return

            if not chunk:
                self.get_logger().debug("UDS peer closed connection; reconnecting")
                return  # EOF -> reconnect

            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self._handle_line(line)

    def _handle_line(self, line: bytes):
        """Parse one NDJSON line; update the last-pulse time iff a valid alive pulse.

        Any parse failure or non-"alive" message (including a hypothetical
        future "down" message) is silently ignored -- it is never a reason
        to mark a pulse fresh. This is the only place `_last_pulse_s` is
        ever written.
        """
        try:
            obj = json.loads(line)
        except (json.JSONDecodeError, UnicodeDecodeError):
            return

        if not isinstance(obj, dict) or obj.get("type") != "alive":
            return

        with self._last_pulse_lock:
            self._last_pulse_s = self._now_s()

    def destroy_node(self):
        """Stop the reader thread before tearing down the node."""
        self._stop_event.set()
        if self._reader_thread.is_alive():
            self._reader_thread.join(timeout=THREAD_JOIN_TIMEOUT_S)
            if self._reader_thread.is_alive():
                self.get_logger().warn(
                    "uds-alive-reader thread did not exit within "
                    f"{THREAD_JOIN_TIMEOUT_S}s of shutdown"
                )
        super().destroy_node()


def main(args=None):
    """Entry point for the bridge node."""
    rclpy.init(args=args)
    node = CommsBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        # SIGINT raises KeyboardInterrupt; SIGTERM (e.g. `ros2 launch`
        # tearing the pipeline down) is delivered via rclpy's own signal
        # handler as ExternalShutdownException. Both are a clean,
        # externally-requested shutdown, not an error.
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
