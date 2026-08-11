"""ROS2 node: the CARLA sync-mode bridge and the SINGLE owner of world.tick().

This node connects to a CARLA server, puts it into synchronous mode with a
fixed time step, spawns an ego vehicle plus a roof LiDAR, and then runs a
manual tick loop that:

  1. drains the latest `/ads_mode` and `/cmd` (non-blocking spin_once),
  2. decides and applies vehicle control for the coming frame,
  3. advances the simulation with `world.tick()` (this node owns the tick),
  4. pulls the LiDAR scan matching that exact frame,
  5. reads the ego's real speed,
  6. publishes `/carla/lidar`, `/carla/ego_speed`, `/cmd_nominal`,
     `/odd_context` (map geometry around the ego) and `/collision_risk`
     (from an independent `sensor.other.obstacle`, NOT derived from the LiDAR).

Context / risk channels (behaviour layer inputs):
  - `/odd_context` (`OddContext`): each tick, the ego's waypoint gives the lane
    type, lane width, junction membership and speed limit; a bounded walk of
    `waypoint.next()` yields the distance to the next junction and to the next
    safe-stop candidate; the right-lane waypoint gives shoulder availability.
  - `/collision_risk` (`CollisionRisk`): a forward obstacle sensor attached to
    the ego reports the nearest dynamic actor; TTC is distance / closing speed.
    This is a SEPARATE sensor from the LiDAR so the AEB guard has a detection
    source independent of the channel whose loss trips the MRM.

Control policy (never applies manual control while autopilot is engaged):
  - NOMINAL / DEGRADED / RECOVERY -> Traffic-Manager autopilot drives the ego;
    `/cmd` is ignored.
  - Known limitation (DEGRADED is advisory-only here): because DEGRADED is an
    autopilot mode above, the DEGRADED continue-maneuvers the behavior layer
    selects and the arbiter computes (`REDUCED_SPEED_CONTINUE`,
    `LIMP_TO_SAFE_EXIT`) are NOT actuated by this bridge -- in DEGRADED the
    Traffic-Manager autopilot keeps driving at nominal speed and `/cmd` is
    ignored, so their reduced-speed intent is advisory-only in this prototype.
    Only MRM/MRC maneuvers reach the actuator (see SAFETY_CASE.md §2).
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
already jerk-limits the target speed) -- it only maps and applies. Lateral
steer is the one thing NOT delegated to `control_map`: during an override the
node maps `/cmd`'s angular `w` to a small, bounded steer (`k_steer * w`,
clamped to +/-`max_steer`) so a CREEP-to-shoulder maneuver produces a gentle
edge nudge instead of a hard-zeroed wheel.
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

from mrm_msgs.msg import AdsMode, CollisionRisk, OddContext

from mrm_carla_bridge.control_map import ControlCfg, speed_to_control

#: Modes in which we override autopilot and apply `/cmd` directly. DEGRADED is
#: deliberately NOT here: its continue-maneuvers (REDUCED_SPEED_CONTINUE,
#: LIMP_TO_SAFE_EXIT) are computed by the behavior layer but never actuated --
#: the Traffic-Manager autopilot keeps driving in DEGRADED, so those maneuvers
#: are advisory-only (see the class docstring and SAFETY_CASE.md §2).
_OVERRIDE_MODES = (AdsMode.MRM, AdsMode.MRC)

#: Sentinel TTC / distance published on `/collision_risk` when no obstacle is
#: currently detected. Matches the C++ `mrm::CollisionRisk` struct defaults
#: (aeb_reflex.hpp), which the AEB guard treats as "no risk".
_LARGE_TTC_S = 1.0e9

#: Floor on the closing speed (m/s) used in the TTC denominator, so a zero /
#: negative closing speed (obstacle stationary-relative or opening) yields a
#: huge, finite TTC instead of a divide-by-zero.
_CLOSING_SPEED_EPS = 0.1

#: An obstacle detection older than this many ticks (frames) is treated as
#: stale -> `obstacle_present=false`. The obstacle sensor only fires while an
#: actor is in range, so a small tolerance both smooths one-frame gaps and
#: bounds how long a departed obstacle lingers as "present" (~2 x fixed_delta).
_OBSTACLE_STALE_TICKS = 2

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

        # Obstacle sensor -> /collision_risk (independent of the LiDAR). These
        # declared defaults are the AUTHORITATIVE tuning: every pipeline launches
        # this node params-less, so config/aeb.yaml's mrm_carla_bridge section is
        # never loaded and only mirrors these values for documentation (see that
        # file's note). Change them here to retune the sensor.
        self.declare_parameter("detection_range", 30.0)
        self.declare_parameter("hit_radius", 0.5)
        self.declare_parameter("only_dynamics", True)

        # Bounded lateral steer applied from /cmd.w during an override (CREEP).
        self.declare_parameter("k_steer", 1.0)
        self.declare_parameter("max_steer", 0.3)

        # /odd_context waypoint scan geometry.
        self.declare_parameter("waypoint_step_m", 2.0)
        self.declare_parameter("odd_lookahead_m", 50.0)
        self.declare_parameter("safe_point_min_gap_m", 10.0)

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

        self._detection_range = float(self.get_parameter("detection_range").value)
        self._hit_radius = float(self.get_parameter("hit_radius").value)
        self._only_dynamics = bool(self.get_parameter("only_dynamics").value)
        self._k_steer = float(self.get_parameter("k_steer").value)
        self._max_steer = float(self.get_parameter("max_steer").value)
        self._waypoint_step_m = float(self.get_parameter("waypoint_step_m").value)
        self._odd_lookahead_m = float(self.get_parameter("odd_lookahead_m").value)
        self._safe_point_min_gap_m = float(
            self.get_parameter("safe_point_min_gap_m").value)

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
        self._pub_odd = self.create_publisher(OddContext, "/odd_context", 10)
        self._pub_risk = self.create_publisher(CollisionRisk, "/collision_risk", 10)

        # Subscriptions. Default reliable depth-10 QoS, matching the M1 nodes.
        # Callbacks run on this thread via spin_once, so plain attributes are
        # safe (no lock needed) -- only the LiDAR queue crosses threads.
        self.create_subscription(AdsMode, "/ads_mode", self._on_mode, 10)
        self.create_subscription(Twist, "/cmd", self._on_cmd, 10)

        # State updated by ROS callbacks. Default NOMINAL so autopilot drives
        # in a standalone smoke (no mode_manager running).
        self._mode = AdsMode.NOMINAL
        self._cmd_target = 0.0
        self._cmd_w = 0.0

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
        self._map = None
        self._tm = None
        self._ego = None
        self._lidar = None
        self._obstacle_sensor = None
        # Latest obstacle event, overwritten by the sensor callback (CARLA
        # thread). A single attribute assignment/read is atomic under the GIL,
        # and we only ever read the immutable event object, so no lock is
        # needed; staleness is judged by the event's own frame in the tick loop.
        self._latest_obstacle = None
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
        """Latch the latest commanded target speed + yaw rate (final /cmd).

        `linear.x` is the target speed mapped to throttle/brake; `angular.z`
        (`w`) is the CREEP yaw rate mapped to a bounded lateral steer during an
        override (see `_decide_and_apply`).
        """
        self._cmd_target = float(msg.linear.x)
        self._cmd_w = float(msg.angular.z)
        self._drain_cb_count += 1

    def _on_obstacle(self, event) -> None:
        """Stash the latest obstacle detection (CARLA sensor-thread callback).

        Fires only while a dynamic actor is within the sensor's range, so an
        absent obstacle simply leaves the last event in place; the tick loop
        judges freshness by the event's frame (see `_publish_collision_risk`).
        """
        self._latest_obstacle = event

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
        # Cache the map once: get_waypoint() is called every tick for
        # /odd_context, and rebuilding the map object each tick would be wasteful.
        self._map = self._world.get_map()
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

        # Forward obstacle sensor -> /collision_risk. Independent of the LiDAR
        # (so the AEB guard keeps a detection source even when the LiDAR is the
        # lost sensor). Mounted at the front bumper; it ray-casts along the
        # ego's forward vector and fires while a DYNAMIC actor is within range.
        obstacle_bp = bp_lib.find("sensor.other.obstacle")
        obstacle_bp.set_attribute("distance", str(self._detection_range))
        obstacle_bp.set_attribute("hit_radius", str(self._hit_radius))
        obstacle_bp.set_attribute(
            "only_dynamics", "true" if self._only_dynamics else "false")
        obstacle_transform = carla.Transform(carla.Location(x=2.0, z=1.0))
        self._obstacle_sensor = self._world.spawn_actor(
            obstacle_bp, obstacle_transform, attach_to=self._ego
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
        self._obstacle_sensor.listen(self._on_obstacle)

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
            self._publish_odd_context(stamp)
            self._publish_collision_risk(stamp, frame)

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
        # Lateral: map /cmd's yaw rate to a small, bounded steer so a CREEP
        # maneuver's `w` produces a gentle edge nudge. `control_map` passes
        # steer through as 0.0 (it is speed-only); the bounded lateral lives
        # here because it needs the node's k_steer / max_steer params.
        steer = max(-self._max_steer, min(self._k_steer * self._cmd_w, self._max_steer))
        self._ego.apply_control(
            carla.VehicleControl(
                throttle=0.0,  # brake-only during an override (see docstring)
                brake=float(ctrl.brake),
                steer=float(steer),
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

    # -- /odd_context ----------------------------------------------------

    @staticmethod
    def _lane_type_enum(lane_type) -> int:
        """Map a `carla.LaneType` to the OddContext lane_type enum."""
        if lane_type == carla.LaneType.Driving:
            return OddContext.LANE_DRIVING
        if lane_type == carla.LaneType.Shoulder:
            return OddContext.LANE_SHOULDER
        if lane_type == carla.LaneType.Sidewalk:
            return OddContext.LANE_SIDEWALK
        return OddContext.LANE_OTHER

    def _scan_ahead(self, wp) -> tuple:
        """Walk `wp.next(step)` up to the lookahead for junction + safe-stop.

        Returns `(dist_to_junction_m, dist_to_safe_stop_m)`, each in metres or
        -1.0 if not found within the lookahead:
          - dist_to_junction_m: distance to the FIRST waypoint that is in a
            junction.
          - dist_to_safe_stop_m: distance to the START of the first continuous
            non-junction Driving run at least `safe_point_min_gap_m` long -- i.e.
            the nearest point from which there is enough clear lane ahead to
            hold a stop.
        `next()` can branch (multiple successors) at junctions; we follow the
        first successor, which is sufficient for a coarse geometry estimate.
        """
        step = self._waypoint_step_m
        junction_dist = -1.0
        safe_stop_dist = -1.0
        run_len = 0.0
        run_start_dist = -1.0
        dist = 0.0
        cur = wp
        while dist < self._odd_lookahead_m:
            nxts = cur.next(step)
            if not nxts:
                break
            cur = nxts[0]
            dist += step
            is_junction = bool(cur.is_junction)
            is_driving = cur.lane_type == carla.LaneType.Driving

            if is_junction and junction_dist < 0.0:
                junction_dist = dist

            if is_driving and not is_junction:
                if run_len == 0.0:
                    run_start_dist = dist  # first waypoint of this clear run
                run_len += step
                if safe_stop_dist < 0.0 and run_len >= self._safe_point_min_gap_m:
                    safe_stop_dist = run_start_dist
            else:
                run_len = 0.0
                run_start_dist = -1.0

            if junction_dist >= 0.0 and safe_stop_dist >= 0.0:
                break
        return junction_dist, safe_stop_dist

    @staticmethod
    def _lane_offset(ego_loc, wp) -> float:
        """Signed lateral offset (m) of the ego from its lane centre.

        Positive = ego is to the RIGHT of the lane centreline (the waypoint sits
        on the centreline; we project the ego->centre delta onto the lane's
        right vector).
        """
        right = wp.transform.get_right_vector()
        dx = ego_loc.x - wp.transform.location.x
        dy = ego_loc.y - wp.transform.location.y
        return float(dx * right.x + dy * right.y)

    def _publish_odd_context(self, stamp) -> None:
        """Publish `/odd_context`: lane + junction geometry around the ego."""
        msg = OddContext()
        msg.header.stamp = stamp
        msg.header.frame_id = "map"
        msg.speed_limit_mps = float(self._ego.get_speed_limit()) / 3.6

        ego_loc = self._ego.get_location()
        # lane_type=Any so we report the lane the ego actually occupies (e.g. a
        # shoulder), not the nearest DRIVING lane a default snap would return.
        wp = self._map.get_waypoint(
            ego_loc, project_to_road=True, lane_type=carla.LaneType.Any)
        if wp is None:
            # Off any known lane: publish a conservative "no geometry" context.
            msg.in_junction = False
            msg.dist_to_junction_m = -1.0
            msg.dist_to_safe_stop_m = -1.0
            msg.lane_type = OddContext.LANE_OTHER
            msg.shoulder_available = False
            msg.lane_width_m = 0.0
            msg.lane_offset_m = 0.0
            self._pub_odd.publish(msg)
            return

        junction_dist, safe_stop_dist = self._scan_ahead(wp)
        right = wp.get_right_lane()
        msg.in_junction = bool(wp.is_junction)
        msg.dist_to_junction_m = float(junction_dist)
        msg.dist_to_safe_stop_m = float(safe_stop_dist)
        msg.lane_type = self._lane_type_enum(wp.lane_type)
        msg.shoulder_available = bool(
            right is not None and right.lane_type == carla.LaneType.Shoulder)
        msg.lane_width_m = float(wp.lane_width)
        msg.lane_offset_m = self._lane_offset(ego_loc, wp)
        self._pub_odd.publish(msg)

    # -- /collision_risk -------------------------------------------------

    def _publish_collision_risk(self, stamp, frame: int) -> None:
        """Publish `/collision_risk` from the latest obstacle-sensor detection.

        obstacle_present is true only when the stashed detection is for the
        current (or immediately preceding) frame; a stale / absent detection
        publishes the no-risk sentinels the AEB guard ignores (obstacle_class
        UNKNOWN, closing_speed 0, TTC large).

        For a live detection:
          - `obstacle_class` is read from the detected actor's `type_id`
            (`vehicle.*` -> VEHICLE, `walker.*` -> VRU, any other actor ->
            STATIC, unreadable / absent -> UNKNOWN); it indexes the AEB guard's
            per-class thresholds.
          - `closing_speed_mps` is the relative velocity PROJECTED onto the
            ego's forward axis, `(v_ego - v_obstacle) . forward`. Positive means
            the gap is closing along where the ego points (approaching);
            <= 0 means receding or crossing laterally. This is the signal the
            direction-aware AEB reflex gates on, so a lead vehicle pulling away
            or an actor crossing sideways is never read as an imminent closure.
          - `ttc_s` is `distance / closing` only while closing exceeds the eps
            floor; otherwise a large sentinel (no finite time-to-collision when
            not actually closing).
        """
        msg = CollisionRisk()
        msg.header.stamp = stamp
        msg.header.frame_id = "ego"

        evt = self._latest_obstacle  # atomic read of the freshest event
        if evt is None or (frame - evt.frame) > _OBSTACLE_STALE_TICKS:
            msg.obstacle_present = False
            msg.obstacle_class = CollisionRisk.CLASS_UNKNOWN
            msg.distance_m = float(self._detection_range)
            msg.closing_speed_mps = 0.0
            msg.ttc_s = _LARGE_TTC_S
            self._pub_risk.publish(msg)
            return

        other = evt.other_actor
        distance = float(evt.distance)
        closing_speed = self._projected_closing_speed(other)

        msg.obstacle_present = True
        msg.obstacle_class = self._classify_obstacle(other)
        msg.distance_m = distance
        msg.closing_speed_mps = float(closing_speed)
        if closing_speed > _CLOSING_SPEED_EPS:
            msg.ttc_s = float(distance / max(closing_speed, _CLOSING_SPEED_EPS))
        else:
            msg.ttc_s = _LARGE_TTC_S
        self._pub_risk.publish(msg)

    @staticmethod
    def _classify_obstacle(other) -> int:
        """Map a detected actor's `type_id` to a CollisionRisk CLASS_* constant.

        `vehicle.*` -> VEHICLE, `walker.*` -> VRU, any other readable actor ->
        STATIC (props, static meshes, etc.); a missing actor or an unreadable
        `type_id` (actor destroyed between detection and publish) -> UNKNOWN.
        """
        if other is None:
            return CollisionRisk.CLASS_UNKNOWN
        try:
            type_id = other.type_id
        except RuntimeError:
            return CollisionRisk.CLASS_UNKNOWN  # actor gone
        if type_id.startswith("vehicle."):
            return CollisionRisk.CLASS_VEHICLE
        if type_id.startswith("walker."):
            return CollisionRisk.CLASS_VRU
        return CollisionRisk.CLASS_STATIC

    def _projected_closing_speed(self, other) -> float:
        """Closing speed projected onto the ego's forward axis (m/s).

        `(v_ego - v_obstacle) . forward`, where `forward` is the ego's forward
        unit vector. Positive => approaching along the ego's heading; <= 0 =>
        receding or crossing. A missing actor or an unreadable velocity yields
        0.0 (treated as pacing the ego), so an unidentifiable detection cannot
        manufacture a false imminent closure -- it just fails the AEB reflex's
        `closing_speed_mps > 0` gate.
        """
        if other is None:
            return 0.0
        try:
            v_obstacle = other.get_velocity()
        except RuntimeError:
            return 0.0  # actor gone; assume it paces the ego -> no closure
        forward = self._ego.get_transform().get_forward_vector()
        v_ego = self._ego.get_velocity()
        rel_x = v_ego.x - v_obstacle.x
        rel_y = v_ego.y - v_obstacle.y
        rel_z = v_ego.z - v_obstacle.z
        return rel_x * forward.x + rel_y * forward.y + rel_z * forward.z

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
        if self._obstacle_sensor is not None:
            try:
                self._obstacle_sensor.stop()
            except Exception as exc:  # noqa: BLE001 - best-effort cleanup
                self.get_logger().warn(f"obstacle_sensor.stop() failed: {exc}")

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
        if self._obstacle_sensor is not None:
            try:
                self._obstacle_sensor.destroy()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"obstacle_sensor.destroy() failed: {exc}")
            self._obstacle_sensor = None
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
