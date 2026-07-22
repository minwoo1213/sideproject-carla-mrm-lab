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
