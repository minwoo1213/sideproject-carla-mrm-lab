"""ROS2 node: the CARLA sync-mode bridge and the SINGLE owner of world.tick().

This node connects to a CARLA server, puts it into synchronous mode with a
fixed time step, spawns an ego vehicle plus a roof LiDAR, and then runs a
manual tick loop that:

  1. drains the latest `/ads_mode` and `/cmd` (non-blocking spin_once),
  2. decides and applies vehicle control for the coming frame,
  3. advances the simulation with `world.tick()` (this node owns the tick),
  4. pulls the LiDAR scan matching that exact frame,
  5. reads the ego's real speed,
  6. publishes `/carla/lidar`, `/carla/ego_speed`, `/cmd_nominal`.

Control policy (never applies manual control while autopilot is engaged):
  - NOMINAL / DEGRADED / RECOVERY -> Traffic-Manager autopilot drives the ego;
    `/cmd` is ignored.
  - The first tick that enters MRM or MRC disables autopilot exactly once
    (edge-triggered) and thereafter applies `speed_to_control(/cmd.linear.x,
    real_speed, cfg)` every tick until a non-override mode returns. Throttle
    is forced to 0 during an override (brake-only actuation), so a safety
    maneuver can never command acceleration -- see `_decide_and_apply`.

Fail-safe: the whole run is wrapped in try/finally. On shutdown (SIGINT,
SIGTERM, or any exception) the node commands a full brake, commits it with a
final tick, destroys its actors, and -- critically -- restores the server's
asynchronous settings so the simulator is never left frozen waiting for ticks.

The Twist->VehicleControl arithmetic lives in the pure, unit-tested
`control_map` module; this node does no jerk limiting of its own (the arbiter
already jerk-limits the target speed) -- it only maps and applies.
"""
from __future__ import annotations

import math
import queue
import random
import signal
import time
from typing import Optional

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

import carla

from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32

from mrm_msgs.msg import AdsMode

from mrm_carla_bridge.control_map import ControlCfg, speed_to_control

#: Modes in which we override autopilot and apply `/cmd` directly.
_OVERRIDE_MODES = (AdsMode.MRM, AdsMode.MRC)

#: Upper bound on non-blocking spin_once calls per tick. Each processes at most
#: one ready callback; looping lets a burst of `/cmd`/`/ads_mode` messages be
#: drained to the freshest value without ever blocking the tick loop.
_MAX_SPINS_PER_TICK = 10

#: Bytes per LiDAR point in CARLA's raw buffer: float32 x, y, z, intensity.
_LIDAR_POINT_STEP = 16


class CarlaBridgeNode(Node):
    """Owns the CARLA sync tick; bridges ego speed + LiDAR to ROS and `/cmd` back."""

    def __init__(self, **kwargs):
        """Declare parameters, create publishers/subscribers, and init state.

        CARLA connection and actor spawning happen in `run()` (inside the
        try/finally), not here, so that a setup failure still hits the cleanup
        path that restores the server to asynchronous mode.
        """
        super().__init__("mrm_carla_bridge", **kwargs)

        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 2000)
        self.declare_parameter("fixed_delta", 0.05)
        self.declare_parameter("tm_port", 8000)
        self.declare_parameter("kp", 0.5)
        self.declare_parameter("max_brake", 1.0)
        self.declare_parameter("creep_throttle", 0.3)
        self.declare_parameter("target_speed", 8.0)
        self.declare_parameter("seed", 0)
        self.declare_parameter("vehicle_filter", "vehicle.tesla.model3")
        self.declare_parameter("lidar_channels", 32)
        self.declare_parameter("lidar_range", 50.0)
        self.declare_parameter("lidar_points_per_second", 128000)
        self.declare_parameter("lidar_frame_id", "ego_lidar")

        self._host = self.get_parameter("host").value
        self._port = int(self.get_parameter("port").value)
        self._fixed_delta = float(self.get_parameter("fixed_delta").value)
        self._tm_port = int(self.get_parameter("tm_port").value)
        self._seed = int(self.get_parameter("seed").value)
        self._vehicle_filter = self.get_parameter("vehicle_filter").value
        self._lidar_channels = int(self.get_parameter("lidar_channels").value)
        self._lidar_range = float(self.get_parameter("lidar_range").value)
        self._lidar_pps = int(self.get_parameter("lidar_points_per_second").value)
        self._lidar_frame_id = self.get_parameter("lidar_frame_id").value

        self._cfg = ControlCfg(
            kp=float(self.get_parameter("kp").value),
            max_brake=float(self.get_parameter("max_brake").value),
            creep_throttle=float(self.get_parameter("creep_throttle").value),
        )
        self._target_speed = float(self.get_parameter("target_speed").value)

        # Publishers. Small depth on the sensor stream; the M1 monitor keys on
        # arrival timing, not history.
        self._pub_lidar = self.create_publisher(PointCloud2, "/carla/lidar", 5)
        self._pub_speed = self.create_publisher(Float32, "/carla/ego_speed", 10)
        self._pub_cmd_nominal = self.create_publisher(Twist, "/cmd_nominal", 10)

        # Subscriptions. Default reliable depth-10 QoS, matching the M1 nodes.
        # Callbacks run on this thread via spin_once, so plain attributes are
        # safe (no lock needed) -- only the LiDAR queue crosses threads.
        self.create_subscription(AdsMode, "/ads_mode", self._on_mode, 10)
        self.create_subscription(Twist, "/cmd", self._on_cmd, 10)

        # State updated by ROS callbacks. Default NOMINAL so autopilot drives
        # in a standalone smoke (no mode_manager running).
        self._mode = AdsMode.NOMINAL
        self._cmd_target = 0.0

        # Bumped by every subscription callback; `_drain_ros` watches it to
        # stop spinning as soon as a spin processes nothing (queues drained),
        # instead of always burning all `_MAX_SPINS_PER_TICK` spins.
        self._drain_cb_count = 0

        # NOMINAL intent published every tick; MVP is a constant target speed
        # since the Traffic Manager actually drives in NOMINAL.
        self._nominal_twist = Twist()
        self._nominal_twist.linear.x = self._target_speed

        # CARLA handles / lifecycle state, populated in _setup_carla().
        self._client: Optional[carla.Client] = None
        self._world = None
        self._tm = None
        self._ego = None
        self._lidar = None
        self._original_settings = None
        self._lidar_queue: "queue.Queue" = queue.Queue()
        self._autopilot_on = False
        self._shutdown_done = False

        # Set by our own SIGINT/SIGTERM handler (rclpy's signal handling is
        # disabled in main) so the tick loop can finish its current iteration
        # and shut down in order, instead of the context being torn down
        # mid-publish (which would raise RCLError and leave a traceback).
        self._stop_requested = False

    def request_stop(self, *_args) -> None:
        """Signal-handler-safe stop request: flip the flag, do nothing heavy."""
        self._stop_requested = True

    # -- ROS callbacks ---------------------------------------------------

    def _on_mode(self, msg: AdsMode) -> None:
        """Latch the latest arbitration mode."""
        self._mode = int(msg.mode)
        self._drain_cb_count += 1

    def _on_cmd(self, msg: Twist) -> None:
        """Latch the latest commanded target speed (arbiter output)."""
        self._cmd_target = float(msg.linear.x)
        self._drain_cb_count += 1

    # -- lifecycle -------------------------------------------------------

    def run(self) -> None:
        """Connect, set up sync mode, then run the tick loop until shutdown.

        The finally guarantees the simulator is restored to async and actors
        are destroyed even if setup or the loop raises.
        """
        try:
            self._setup_carla()
            self._tick_loop()
        finally:
            self._safe_shutdown()

    def _setup_carla(self) -> None:
        """Connect, enable synchronous mode + TM, spawn ego + LiDAR, settle."""
        rng = random.Random(self._seed)

        self._client = carla.Client(self._host, self._port)
        self._client.set_timeout(15.0)
        self.get_logger().info(
            f"connecting to CARLA {self._host}:{self._port} "
            f"(client {self._client.get_client_version()}, "
            f"server {self._client.get_server_version()})"
        )

        self._world = self._client.get_world()
        self._original_settings = self._world.get_settings()

        # Traffic Manager in sync mode on a FIXED port (exactly one TM ticks).
        self._tm = self._client.get_trafficmanager(self._tm_port)
        self._tm.set_synchronous_mode(True)
        self._tm.set_random_device_seed(self._seed)

        settings = self._world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = self._fixed_delta
        self._world.apply_settings(settings)

        bp_lib = self._world.get_blueprint_library()

        # Ego vehicle: prefer the configured blueprint, else any vehicle.
        vehicle_bps = bp_lib.filter(self._vehicle_filter)
        if not vehicle_bps:
            vehicle_bps = bp_lib.filter("vehicle.*")
        vehicle_bp = vehicle_bps[0]
        vehicle_bp.set_attribute("role_name", "ego")

        spawn_points = self._world.get_map().get_spawn_points()
        rng.shuffle(spawn_points)
        for sp in spawn_points:
            self._ego = self._world.try_spawn_actor(vehicle_bp, sp)
            if self._ego is not None:
                break
        if self._ego is None:
            raise RuntimeError("failed to spawn ego: all spawn points occupied")
        self.get_logger().info(
            f"spawned ego {vehicle_bp.id} (id={self._ego.id})"
        )

        # Roof LiDAR, one full sweep per tick (rotation_frequency == 1/delta).
        lidar_bp = bp_lib.find("sensor.lidar.ray_cast")
        lidar_bp.set_attribute("channels", str(self._lidar_channels))
        lidar_bp.set_attribute("range", str(self._lidar_range))
        lidar_bp.set_attribute("rotation_frequency", str(1.0 / self._fixed_delta))
        lidar_bp.set_attribute("points_per_second", str(self._lidar_pps))
        lidar_bp.set_attribute("upper_fov", "10.0")
        lidar_bp.set_attribute("lower_fov", "-30.0")
        lidar_transform = carla.Transform(carla.Location(x=0.0, z=2.4))
        self._lidar = self._world.spawn_actor(
            lidar_bp, lidar_transform, attach_to=self._ego
        )

        # Settle: one tick registers the freshly spawned actors before we
        # trust their transform / start streaming sensor data.
        self._world.tick()

        # Engage autopilot for the default NOMINAL mode, then start streaming
        # the LiDAR (after the settle tick, so the first loop tick yields the
        # first scan whose frame we consume).
        self._ego.set_autopilot(True, self._tm_port)
        self._autopilot_on = True
        self._lidar.listen(self._lidar_queue.put)

        self.get_logger().info(
            f"sync mode on: fixed_delta={self._fixed_delta}s tm_port={self._tm_port} "
            f"lidar={self._lidar_channels}ch/{self._lidar_pps}pps; tick loop starting"
        )

    def _tick_loop(self) -> None:
        """The single tick owner: drain ROS, apply control, tick, publish.

        Paced to one tick per `fixed_delta` of wall-clock time so simulation
        time tracks real time (~20 Hz for the default 0.05 s step). Without
        this the loop free-runs and the server ticks several times faster than
        real time, which would desynchronise the M1 nodes' wall-clock-based
        freshness gating and jerk limiting.
        """
        current_speed = 0.0
        tick_count = 0
        next_tick_at = time.monotonic()
        while rclpy.ok() and not self._stop_requested:
            self._drain_ros()
            self._decide_and_apply(current_speed)

            frame = self._world.tick()

            lidar_meas = self._pop_lidar_for_frame(frame)
            current_speed = self._ego_speed()

            stamp = self.get_clock().now().to_msg()
            if lidar_meas is not None:
                self._pub_lidar.publish(self._lidar_to_pc2(lidar_meas, stamp))
            speed_msg = Float32()
            speed_msg.data = float(current_speed)
            self._pub_speed.publish(speed_msg)
            self._pub_cmd_nominal.publish(self._nominal_twist)

            tick_count += 1
            if tick_count % 40 == 0:
                self.get_logger().info(
                    f"tick {tick_count}: mode={self._mode} "
                    f"speed={current_speed:.2f} m/s autopilot={self._autopilot_on}"
                )

            # Real-time pacing: sleep the remainder of this tick's wall-clock
            # budget. If we fell behind, resync the schedule rather than
            # sprinting to catch up.
            next_tick_at += self._fixed_delta
            sleep_s = next_tick_at - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)
            else:
                next_tick_at = time.monotonic()

    def _drain_ros(self) -> None:
        """Process all currently-ready ROS callbacks without blocking the tick.

        `spin_once(timeout_sec=0.0)` handles at most one ready callback and
        returns immediately when none are ready, so this bounded loop converges
        to the freshest `/ads_mode` and `/cmd` each iteration yet never stalls.
        It stops early once a spin fires no subscription callback (queues are
        drained), so an idle tick does not burn all `_MAX_SPINS_PER_TICK` spins;
        a burst larger than the cap simply spills to the next tick (unchanged).
        """
        for _ in range(_MAX_SPINS_PER_TICK):
            before = self._drain_cb_count
            rclpy.spin_once(self, timeout_sec=0.0)
            if self._drain_cb_count == before:
                break

    def _decide_and_apply(self, current_speed: float) -> None:
        """Apply control for the coming frame per the latched mode.

        Autopilot modes ensure autopilot is engaged and never apply `/cmd`.
        The first override tick disables autopilot exactly once, then every
        override tick applies the mapped control (effective on the next tick).

        Fail-safe direction: in an override (MRM/MRC) we actuate brake-only --
        `speed_to_control`'s throttle output is forced to 0 here. Without this,
        the first MRM tick (autopilot just disabled, `_cmd_target` still the
        stale NOMINAL target, real speed ~= target so neither the stop nor the
        overspeed branch fires) would apply creep throttle during a safety
        maneuver, contradicting the plan's 'throttle=0 during MRM' invariant.
        Clamping here keeps `speed_to_control` a general, pure map while
        guaranteeing a safety maneuver can never command acceleration.
        """
        if self._mode not in _OVERRIDE_MODES:
            if not self._autopilot_on:
                self._ego.set_autopilot(True, self._tm_port)
                self._autopilot_on = True
            return

        if self._autopilot_on:
            self._ego.set_autopilot(False, self._tm_port)
            self._autopilot_on = False
            self.get_logger().warn(
                f"override engaged (mode={self._mode}); autopilot off, applying /cmd"
            )

        ctrl = speed_to_control(self._cmd_target, current_speed, self._cfg)
        self._ego.apply_control(
            carla.VehicleControl(
                throttle=0.0,  # brake-only during an override (see docstring)
                brake=float(ctrl.brake),
                steer=float(ctrl.steer),
            )
        )

    def _pop_lidar_for_frame(self, frame: int) -> Optional[object]:
        """Return the LiDAR scan whose frame matches this tick, else None.

        The sensor callback fires on CARLA's own delivery thread, so scans
        arrive via a thread-safe queue. Stale scans (frame < this tick) are
        discarded; if the matching scan has not been delivered within a short
        wait we skip publishing this frame rather than stall the tick.

        The `timeout` is a deliberate safety valve, not an expected path: in
        sync mode with rotation_frequency == 1/delta exactly one scan is
        produced per tick, so the matching scan is normally already queued.
        The bounded wait only guards a rare late delivery, and a single
        ~0.2 s stall (well under the monitor's 3-consecutive-miss trip) merely
        pauses the sim -- it can neither false-trip SENSOR-LOST nor accelerate
        the ego.
        """
        while True:
            try:
                # timeout = deliberate valve (see docstring), not the hot path.
                meas = self._lidar_queue.get(timeout=self._fixed_delta * 4.0)
            except queue.Empty:
                return None
            if meas.frame == frame:
                return meas
            if meas.frame > frame:
                # Should not happen (we own the tick); avoid consuming a scan
                # that belongs to a future frame.
                return None
            # meas.frame < frame: stale leftover; drop and keep draining.

    def _ego_speed(self) -> float:
        """Magnitude of the ego's velocity vector, in m/s (the real speed)."""
        v = self._ego.get_velocity()
        return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)

    def _lidar_to_pc2(self, lidar_meas, stamp) -> PointCloud2:
        """Convert a CARLA LiDAR measurement to a ROS PointCloud2.

        CARLA's raw buffer is flat float32 [x, y, z, intensity] per point. The
        y axis is flipped (CARLA UE left-handed y-right -> ROS REP-103 y-left)
        and the buffer is packed directly into the message with no per-point
        Python loop.
        """
        pts = np.frombuffer(lidar_meas.raw_data, dtype=np.float32).reshape(-1, 4).copy()
        pts[:, 1] = -pts[:, 1]

        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = self._lidar_frame_id
        msg.height = 1
        msg.width = pts.shape[0]
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = _LIDAR_POINT_STEP
        msg.row_step = _LIDAR_POINT_STEP * pts.shape[0]
        msg.data = pts.tobytes()
        msg.is_dense = True
        return msg

    def _safe_shutdown(self) -> None:
        """Brake, destroy actors, and restore async settings (idempotent).

        Every step is guarded so one failure cannot skip the critical
        restoration of asynchronous mode -- otherwise the server would stay
        frozen waiting for ticks that will never come.
        """
        if self._shutdown_done:
            return
        self._shutdown_done = True
        self.get_logger().info("shutting down: braking + restoring async sim")

        if self._lidar is not None:
            try:
                self._lidar.stop()
            except Exception as exc:  # noqa: BLE001 - best-effort cleanup
                self.get_logger().warn(f"lidar.stop() failed: {exc}")

        # Command a full stop and commit it with one final tick.
        if self._ego is not None:
            try:
                self._ego.set_autopilot(False, self._tm_port)
                self._ego.apply_control(
                    carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)
                )
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"final brake command failed: {exc}")
        if self._world is not None:
            try:
                self._world.tick()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"final tick failed: {exc}")

        if self._lidar is not None:
            try:
                self._lidar.destroy()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"lidar.destroy() failed: {exc}")
            self._lidar = None
        if self._ego is not None:
            try:
                self._ego.destroy()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"ego.destroy() failed: {exc}")
            self._ego = None

        if self._tm is not None:
            try:
                self._tm.set_synchronous_mode(False)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"tm async restore failed: {exc}")

        if self._world is not None and self._original_settings is not None:
            try:
                self._world.apply_settings(self._original_settings)
                self.get_logger().info("async sim settings restored")
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"FAILED to restore async settings: {exc}")


def main(args=None):
    """Entry point: init rclpy, run the tick loop, always clean up.

    rclpy's own signal handling is disabled so a SIGINT/SIGTERM does not tear
    down the context mid-tick (which would make an in-flight publish raise
    RCLError). Instead our handler sets a flag; the tick loop notices it,
    exits, and shutdown runs in order (brake -> restore async -> destroy)
    while the context is still valid for logging.
    """
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = CarlaBridgeNode()
    signal.signal(signal.SIGINT, node.request_stop)
    signal.signal(signal.SIGTERM, node.request_stop)
    try:
        node.run()
    except KeyboardInterrupt:
        # Belt-and-suspenders: if a KeyboardInterrupt still slips through,
        # run()'s finally has already restored the sim and destroyed actors.
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
