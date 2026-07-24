"""Pure Twist(target speed) -> CARLA VehicleControl mapping.

No ROS, no CARLA, no I/O -- just the arithmetic that turns a commanded
target speed and the vehicle's current speed into a throttle/brake/steer
triple. Kept separate from the CARLA bridge node (added in a later task)
so it is unit-testable without a running ROS graph or a CARLA server.
"""
from __future__ import annotations

from collections import namedtuple

#: throttle/brake/steer output, each in the CARLA VehicleControl [0, 1] range
#: (steer is signed in general, but this MVP always passes through 0.0).
Control = namedtuple("Control", "throttle brake steer")

#: kp: proportional gain applied to the speed error (or current speed, for
#:     the commanded-stop case) to compute brake.
#: max_brake: upper clamp on the computed brake value.
#: creep_throttle: constant mild throttle applied while at/below target speed.
ControlCfg = namedtuple("ControlCfg", "kp max_brake creep_throttle")

#: target speeds at or below this threshold are treated as a commanded stop.
_STOP_THRESHOLD_MPS = 0.05


def _clamp(x: float, lo: float, hi: float) -> float:
    """Clamp `x` to the closed interval [lo, hi]."""
    return max(lo, min(x, hi))


def speed_to_control(
    target_speed: float, current_speed: float, cfg: ControlCfg
) -> Control:
    """Map a target/current speed pair to a throttle/brake/steer command.

    Three branches:
    - `target_speed <= 0.05`: commanded stop -> brake proportional to the
      *current* speed (bring the vehicle to a halt), no throttle.
    - `current_speed > target_speed`: overspeed -> brake proportional to the
      excess speed, no throttle.
    - otherwise (at or below a positive target): mild constant creep
      throttle toward the target, no brake.

    Brake is always clamped to `[0.0, cfg.max_brake]`, so it is never
    negative (e.g. while reversing) and never exceeds the configured max.
    Steering is a passthrough 0.0 for this MVP straight-line stop.
    """
    if target_speed <= _STOP_THRESHOLD_MPS:
        throttle = 0.0
        brake = _clamp(cfg.kp * current_speed, 0.0, cfg.max_brake)
    elif current_speed > target_speed:
        throttle = 0.0
        brake = _clamp(cfg.kp * (current_speed - target_speed), 0.0, cfg.max_brake)
    else:
        throttle = cfg.creep_throttle
        brake = 0.0

    steer = 0.0
    return Control(throttle, brake, steer)
