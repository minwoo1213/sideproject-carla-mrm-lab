import numpy as np
from mrm_evaluator.metrics import (
    time_to_stop, peak_decel, peak_jerk, mrm_trip_verdict,
    stop_location, junction_cleared, maneuver_sequence, aeb_activations,
    maneuver_verdict,
)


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


# -- stop_location ---------------------------------------------------------

def test_stop_location_is_in_junction_when_stopped_in_junction():
    t = np.array([0.0, 1.0, 2.0])
    in_junction = np.array([False, True, True])
    dist_to_safe_stop_m = np.array([-1.0, -1.0, -1.0])
    assert stop_location(t, in_junction, dist_to_safe_stop_m, stop_time=2.0) == "in_junction"


def test_stop_location_is_at_safe_point_when_close_to_safe_stop():
    t = np.array([0.0, 1.0, 2.0])
    in_junction = np.array([False, False, False])
    dist_to_safe_stop_m = np.array([10.0, 5.0, 1.5])   # <= 2.0 m eps at stop
    assert stop_location(t, in_junction, dist_to_safe_stop_m, stop_time=2.0) == "at_safe_point"


def test_stop_location_is_in_lane_otherwise():
    t = np.array([0.0, 1.0, 2.0])
    in_junction = np.array([False, False, False])
    dist_to_safe_stop_m = np.array([-1.0, -1.0, -1.0])  # -1 = none in lookahead
    assert stop_location(t, in_junction, dist_to_safe_stop_m, stop_time=2.0) == "in_lane"


# -- junction_cleared --------------------------------------------------------

def test_junction_cleared_true_when_in_junction_then_exits_before_stop():
    t = np.array([0.0, 1.0, 2.0, 3.0])
    in_junction = np.array([False, True, True, False])
    assert junction_cleared(t, in_junction, mrm_start_time=0.0, stop_time=3.0) is True


def test_junction_cleared_false_when_still_in_junction_at_stop():
    t = np.array([0.0, 1.0, 2.0])
    in_junction = np.array([False, True, True])
    assert junction_cleared(t, in_junction, mrm_start_time=0.0, stop_time=2.0) is False


def test_junction_cleared_false_when_never_in_junction():
    t = np.array([0.0, 1.0, 2.0])
    in_junction = np.array([False, False, False])
    assert junction_cleared(t, in_junction, mrm_start_time=0.0, stop_time=2.0) is False


# -- maneuver_sequence --------------------------------------------------------

def test_maneuver_sequence_collapses_consecutive_duplicates():
    names = ["NONE", "NONE", "CLEAR_CONFLICT_ZONE", "CLEAR_CONFLICT_ZONE", "PROMPT_STOP"]
    assert maneuver_sequence(names) == ["NONE", "CLEAR_CONFLICT_ZONE", "PROMPT_STOP"]


def test_maneuver_sequence_single_repeated_value():
    assert maneuver_sequence(["PROMPT_STOP", "PROMPT_STOP"]) == ["PROMPT_STOP"]


def test_maneuver_sequence_empty_input():
    assert maneuver_sequence([]) == []


# -- aeb_activations ----------------------------------------------------------

def test_aeb_activations_counts_cmd_zero_while_planned_positive():
    cmd = np.array([0.0, 0.0, 3.0, 0.0])
    cmd_planned = np.array([2.0, 0.0, 3.0, 1.5])
    # idx0: cmd=0 & planned=2.0>0 -> counts; idx1: planned=0 -> no; idx2: cmd!=0 -> no;
    # idx3: cmd=0 & planned=1.5>0 -> counts.
    assert aeb_activations(cmd, cmd_planned) == 2


def test_aeb_activations_zero_when_cmd_tracks_planned():
    cmd = np.array([1.0, 2.0, 0.0])
    cmd_planned = np.array([1.0, 2.0, 0.0])
    assert aeb_activations(cmd, cmd_planned) == 0


# -- maneuver_verdict ----------------------------------------------------------

def test_maneuver_verdict_questionable_when_stopped_in_junction():
    assert maneuver_verdict("in_junction") == "questionable"


def test_maneuver_verdict_justified_when_stopped_in_lane():
    assert maneuver_verdict("in_lane") == "justified"


def test_maneuver_verdict_justified_when_stopped_at_safe_point():
    assert maneuver_verdict("at_safe_point") == "justified"
