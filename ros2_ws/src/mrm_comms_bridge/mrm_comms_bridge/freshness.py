"""Pure freshness-gate logic for the comms bridge.

No ROS, no sockets, no I/O -- just the boolean judgment of whether the
most recently seen alive pulse is still "fresh enough" to justify
publishing a `/comms_heartbeat` message right now. Kept separate from
`bridge_node.py` so it is unit-testable without a running ROS graph.
"""
from __future__ import annotations

from typing import Optional


class FreshnessGate:
    """Decides whether the last-seen alive pulse is still fresh."""

    def __init__(self, timeout_s: float):
        """Store the freshness timeout (seconds)."""
        self._timeout_s = timeout_s

    def should_publish(self, now_s: float, last_pulse_s: Optional[float]) -> bool:
        """Return True iff a pulse was ever seen and it is not yet stale.

        True iff `last_pulse_s is not None` and
        `(now_s - last_pulse_s) <= timeout_s`. The boundary case (age
        exactly equal to the timeout) counts as fresh (`<=`, not `<`).
        """
        if last_pulse_s is None:
            return False
        return (now_s - last_pulse_s) <= self._timeout_s
