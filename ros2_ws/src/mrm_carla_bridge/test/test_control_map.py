"""Pure tests for speed_to_control -- no ROS, no CARLA, no mocks needed."""
from mrm_carla_bridge.control_map import ControlCfg, speed_to_control

CFG = ControlCfg(kp=0.5, max_brake=0.8, creep_throttle=0.3)


def test_overspeed_applies_brake_and_no_throttle():
    # Arrange: vehicle going faster than the commanded target speed.
    target_speed = 3.0
    current_speed = 6.0

    # Act
    control = speed_to_control(target_speed, current_speed, CFG)

    # Assert
    assert control.brake > 0.0
    assert control.throttle == 0.0


def test_commanded_stop_while_moving_applies_brake_and_no_throttle():
    # Arrange: target speed at zero (commanded stop) while still moving.
    target_speed = 0.0
    current_speed = 5.0

    # Act
    control = speed_to_control(target_speed, current_speed, CFG)

    # Assert
    assert control.brake > 0.0
    assert control.throttle == 0.0


def test_at_or_below_target_creeps_with_no_brake():
    # Arrange: current speed already at/below the (positive) target speed.
    target_speed = 3.0
    current_speed = 1.0

    # Act
    control = speed_to_control(target_speed, current_speed, CFG)

    # Assert
    assert control.brake == 0.0
    assert control.throttle > 0.0
    assert control.throttle == CFG.creep_throttle


def test_brake_is_clamped_to_max_brake_on_huge_overspeed():
    # Arrange: an extreme overspeed that would blow past max_brake unclamped.
    target_speed = 1.0
    current_speed = 1000.0

    # Act
    control = speed_to_control(target_speed, current_speed, CFG)

    # Assert
    assert control.brake == CFG.max_brake


def test_bigger_overspeed_yields_greater_or_equal_brake():
    # Arrange: two overspeed cases, one worse than the other.
    small_overspeed = speed_to_control(target_speed=5.0, current_speed=6.0, cfg=CFG)
    big_overspeed = speed_to_control(target_speed=5.0, current_speed=9.0, cfg=CFG)

    # Act / Assert: monotonic -- more excess speed never yields less brake.
    assert big_overspeed.brake >= small_overspeed.brake


def test_brake_never_negative_when_current_speed_below_target():
    # Arrange: current speed below a positive target -> creep branch.
    target_speed = 5.0
    current_speed = 1.0

    # Act
    control = speed_to_control(target_speed, current_speed, CFG)

    # Assert
    assert control.brake == 0.0


def test_brake_never_negative_when_current_speed_is_negative():
    # Arrange: reversing (negative current speed), below target.
    target_speed = 5.0
    current_speed = -2.0

    # Act
    control = speed_to_control(target_speed, current_speed, CFG)

    # Assert
    assert control.brake == 0.0


def test_stop_branch_with_zero_current_speed_has_zero_brake():
    # Arrange: commanded stop and vehicle is already stationary.
    target_speed = 0.0
    current_speed = 0.0

    # Act
    control = speed_to_control(target_speed, current_speed, CFG)

    # Assert
    assert control.brake == 0.0
    assert control.throttle == 0.0


def test_target_speed_exactly_at_stop_threshold_falls_into_stop_branch():
    # Arrange: target_speed == 0.05 is the inclusive boundary of the stop branch.
    target_speed = 0.05
    current_speed = 4.0

    # Act
    control = speed_to_control(target_speed, current_speed, CFG)

    # Assert: stop-branch brake is proportional to current_speed alone
    # (kp * current_speed), not to (current_speed - target_speed).
    expected_brake = min(CFG.kp * current_speed, CFG.max_brake)
    assert control.brake == expected_brake
    assert control.throttle == 0.0


def test_steer_is_always_zero_passthrough():
    # Arrange / Act: steering is a straight-line-stop passthrough for the MVP.
    control = speed_to_control(target_speed=3.0, current_speed=6.0, cfg=CFG)

    # Assert
    assert control.steer == 0.0
