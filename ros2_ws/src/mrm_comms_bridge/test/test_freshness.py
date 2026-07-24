"""Pure tests for FreshnessGate -- no ROS, no sockets."""
from mrm_comms_bridge.freshness import FreshnessGate


def test_fresh_pulse_returns_true():
    gate = FreshnessGate(timeout_s=0.25)
    assert gate.should_publish(now_s=1.0, last_pulse_s=0.95) is True


def test_stale_pulse_returns_false():
    gate = FreshnessGate(timeout_s=0.25)
    assert gate.should_publish(now_s=1.0, last_pulse_s=0.5) is False


def test_never_seen_pulse_returns_false():
    gate = FreshnessGate(timeout_s=0.25)
    assert gate.should_publish(now_s=1.0, last_pulse_s=None) is False


def test_boundary_age_equal_to_timeout_returns_true():
    """age == timeout_s must count as fresh (<=, not <)."""
    gate = FreshnessGate(timeout_s=0.25)
    assert gate.should_publish(now_s=1.0, last_pulse_s=0.75) is True


def test_boundary_age_just_over_timeout_returns_false():
    gate = FreshnessGate(timeout_s=0.25)
    assert gate.should_publish(now_s=1.0, last_pulse_s=0.749999) is False
