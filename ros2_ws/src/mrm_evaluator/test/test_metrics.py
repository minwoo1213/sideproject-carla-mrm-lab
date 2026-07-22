import numpy as np
from mrm_evaluator.metrics import time_to_stop, peak_decel, peak_jerk, mrm_trip_verdict


def test_time_to_stop_finds_first_zero_speed():
    t = np.array([0.0, 0.5, 1.0, 1.5])
    v = np.array([8.0, 4.0, 0.0, 0.0])
    assert time_to_stop(t, v) == 1.0


def test_peak_decel_is_max_negative_slope_magnitude():
    t = np.array([0.0, 1.0, 2.0])
    v = np.array([10.0, 7.0, 7.0])          # 3 m/s^2 then 0
    assert abs(peak_decel(t, v) - 3.0) < 1e-6


def test_peak_jerk_matches_expected_value():
    t = np.array([0.0, 0.1, 0.2, 0.3])
    v = np.array([8.0, 8.0, 6.0, 6.0])          # accel=[0,-20,0] -> jerk=[-200,200]
    assert abs(peak_jerk(t, v) - 200.0) < 1e-6


def test_verdict_justified_when_lost_precedes_mrm():
    modes = ["NOMINAL", "MRM", "MRC"]
    health = ["OK", "LOST", "LOST"]
    assert mrm_trip_verdict(modes, health) == "justified"


def test_verdict_false_positive_when_mrm_without_loss():
    modes = ["NOMINAL", "MRM"]
    health = ["OK", "OK"]
    assert mrm_trip_verdict(modes, health) == "false_positive"
