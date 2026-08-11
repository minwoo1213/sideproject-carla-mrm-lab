"""Pure metric functions for MRM episode evaluation (no ROS)."""
from __future__ import annotations
import numpy as np


def time_to_stop(times: np.ndarray, speeds: np.ndarray) -> float:
    """Time of the first sample where speed reaches (approximately) zero."""
    stopped = np.flatnonzero(speeds <= 1e-3)
    return float(times[stopped[0]]) if stopped.size else float("nan")


def peak_decel(times: np.ndarray, speeds: np.ndarray) -> float:
    """Max deceleration magnitude [m/s^2] over the series (0 if never slowing)."""
    dv = np.diff(speeds)
    dt = np.diff(times)
    accel = np.divide(dv, dt, out=np.zeros_like(dv), where=dt > 0)
    decel = -accel
    return float(max(0.0, decel.max())) if decel.size else 0.0


def peak_jerk(times: np.ndarray, speeds: np.ndarray) -> float:
    """Max |jerk| [m/s^3] (magnitude of the change in acceleration)."""
    dt = np.diff(times)
    accel = np.divide(np.diff(speeds), dt, out=np.zeros_like(dt), where=dt > 0)
    if accel.size < 2:
        return 0.0
    dt2 = dt[1:]
    jerk = np.divide(np.diff(accel), dt2, out=np.zeros_like(dt2), where=dt2 > 0)
    return float(np.abs(jerk).max()) if jerk.size else 0.0


def mrm_trip_verdict(mode_series: list[str], health_series: list[str]) -> str:
    """Was entering MRM warranted? justified if a LOST occurred at/before MRM."""
    if "MRM" not in mode_series:
        return "no_trip"
    mrm_idx = mode_series.index("MRM")
    if any(h == "LOST" for h in health_series[: mrm_idx + 1]):
        return "justified"
    return "false_positive"


# Within this many metres of a safe-stop candidate counts as "already there"
# -- one bridge waypoint_step_m (config/*.yaml default 2.0 m) of slack, since
# dist_to_safe_stop_m is a forward-lookahead distance that never lands on
# exactly 0.0 once the ego is physically holding the point.
_SAFE_POINT_EPS_M = 2.0


def _index_at_or_before(times: np.ndarray, t: float) -> int:
    """Index of the last sample with `times[idx] <= t`, clamped to 0 if `t`
    precedes every sample (best-available context rather than raising --
    matches this module's graceful-default style)."""
    idx = int(np.searchsorted(times, t, side="right")) - 1
    return max(idx, 0)


def stop_location(
    context_times: np.ndarray,
    in_junction: np.ndarray,
    dist_to_safe_stop_m: np.ndarray,
    stop_time: float,
) -> str:
    """Classify where the vehicle came to rest -- "in_junction",
    "at_safe_point", or "in_lane" -- from the `/odd_context` sample
    most-recently seen at/before `stop_time` (the `time_to_stop` instant).
    """
    if context_times.size == 0:
        return "in_lane"
    idx = _index_at_or_before(context_times, stop_time)
    if bool(in_junction[idx]):
        return "in_junction"
    dist = float(dist_to_safe_stop_m[idx])
    if np.isfinite(dist) and 0.0 <= dist <= _SAFE_POINT_EPS_M:
        return "at_safe_point"
    return "in_lane"


def junction_cleared(
    context_times: np.ndarray,
    in_junction: np.ndarray,
    mrm_start_time: float,
    stop_time: float,
) -> bool:
    """True iff the ego was in_junction at some point during MRM (between
    `mrm_start_time` and `stop_time`) but had cleared it (`in_junction` False)
    by the stop -- i.e. it cleared the conflict zone before coming to rest.
    """
    if context_times.size == 0:
        return False
    during_mrm = (context_times >= mrm_start_time) & (context_times <= stop_time)
    was_in_junction = bool(np.any(in_junction[during_mrm]))
    stopped_in_junction = bool(in_junction[_index_at_or_before(context_times, stop_time)])
    return was_in_junction and not stopped_in_junction


def maneuver_sequence(names: list[str]) -> list[str]:
    """Ordered, run-length-deduped `/mrm_maneuver` values: consecutive repeats
    collapse to one entry, so the result reads as the maneuver transition
    history, e.g.
    ["NONE","NONE","CLEAR_CONFLICT_ZONE","PROMPT_STOP","PROMPT_STOP"]
    -> ["NONE","CLEAR_CONFLICT_ZONE","PROMPT_STOP"].
    """
    sequence: list[str] = []
    for name in names:
        if not sequence or sequence[-1] != name:
            sequence.append(name)
    return sequence


def aeb_activations(cmd: np.ndarray, cmd_planned: np.ndarray) -> int:
    """Count of index-aligned (`/cmd`, `/cmd_planned`) samples where the AEB
    gate forced a hard stop (`/cmd` ~= 0) while the arbiter's plan called for
    motion (`/cmd_planned` > 0) -- the aeb_guard override signature. Counts
    overriding SAMPLES, not distinct override episodes.
    """
    zero_cmd = np.abs(cmd) <= 1e-3
    planned_motion = cmd_planned > 1e-3
    return int(np.count_nonzero(zero_cmd & planned_motion))


def maneuver_verdict(
    location: str | None = None,
    *,
    aeb_activated: bool = False,
    obstacle_class: str | None = None,
    closing_speed_mps: float | None = None,
) -> str:
    """Was the selected stopping action appropriate? Two contexts share this
    verdict, selected by `aeb_activated`:

    - Stop-location verdict (default, `aeb_activated=False`) -- was the
      behavior-policy MRM maneuver appropriate for where it stopped?
      Justified unless the vehicle stopped inside a junction -- the one
      outcome the policy's P1 clear-the-conflict-zone rule exists to avoid.
      `location` is a `stop_location(...)` result.
    - AEB-cause verdict (`aeb_activated=True`) -- was an AEB reflex brake
      appropriate for the obstacle it braked for? Justified only when the
      obstacle was actually approaching (`closing_speed_mps > 0`, e.g. an
      approaching VRU); questionable when it braked for a
      receding/non-approaching obstacle (`closing_speed_mps <= 0`) -- the
      over-brake `aeb_false_positive_count` flags. `obstacle_class` is
      documentation-only context here: the direction alone gates the
      verdict, mirroring the AEB reflex's own class-agnostic
      `approaching = closing_speed_mps > 0` gate (`aeb_reflex.cpp`).
    """
    if aeb_activated:
        approaching = closing_speed_mps is not None and closing_speed_mps > 0.0
        return "justified" if approaching else "questionable"
    return "questionable" if location == "in_junction" else "justified"


def aeb_false_positive_count(records: list[dict]) -> int:
    """Count AEB activations (`cmd` ~= 0 while `cmd_planned` > 0, the
    `aeb_activations` override signature) where the concurrent
    `closing_speed_mps` <= 0 -- the AEB braked for an obstacle that was not
    actually approaching (over-brake / false positive; the §2 direction-aware
    gate is meant to drive this to zero). Each record is a dict with keys
    `cmd`, `cmd_planned`, `closing_speed_mps` (index-aligned samples, see
    `EvaluatorNode._align_cmd_planned_collision`).
    """
    count = 0
    for record in records:
        zero_cmd = abs(record["cmd"]) <= 1e-3
        planned_motion = record["cmd_planned"] > 1e-3
        not_approaching = record["closing_speed_mps"] <= 0.0
        if zero_cmd and planned_motion and not_approaching:
            count += 1
    return count


def obstacle_class_histogram(records: list[dict]) -> dict[str, int]:
    """Count `/collision_risk.obstacle_class` occurrences across samples
    where `obstacle_present` is true. Each record is a dict with keys
    `obstacle_present` (bool) and `obstacle_class` (class name string, e.g.
    "VEHICLE"). Returns a dict of only the classes actually observed, e.g.
    `{"VEHICLE": 2, "VRU": 1}` -- an absent class means zero occurrences,
    not an explicit 0 entry.
    """
    histogram: dict[str, int] = {}
    for record in records:
        if not record["obstacle_present"]:
            continue
        obstacle_class = record["obstacle_class"]
        histogram[obstacle_class] = histogram.get(obstacle_class, 0) + 1
    return histogram
