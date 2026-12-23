"""Request-scoped monotonic search deadline and cooperative iteration budget."""
import math
import threading
import time

from ..config.configuration import PlanningConfiguration


def _finite(value, name):
    if type(value) not in (int, float):
        raise TypeError(f"{name} must be a built-in number")
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return float(value)


class SharedPlanningBudget:
    """One instance per request; reuse it across every candidate retry.

    Construct at search start, passing the original request acceptance time
    (same monotonic clock) to account for queue and pre-search work.
    Iterations count granted search expansions, not motion primitives.
    Cancellation is separate from resource exhaustion.
    """

    def __init__(self, *, overall_timeout_sec, search_timeout_sec, max_iterations,
                 request_started_monotonic=None, clock=time.monotonic):
        overall = _finite(overall_timeout_sec, "overall_timeout_sec")
        search = _finite(search_timeout_sec, "search_timeout_sec")
        if overall <= 0 or search <= 0:
            raise ValueError("Timeouts must be positive")
        if type(max_iterations) is not int or max_iterations <= 0:
            raise ValueError("max_iterations must be a positive integer")
        if not callable(clock):
            raise TypeError("clock must be callable")
        self._clock = clock
        now = self._now()
        started = now if request_started_monotonic is None else _finite(
            request_started_monotonic, "request_started_monotonic")
        if started > now:
            raise ValueError("Request acceptance time cannot be in the future")
        self._deadline = min(started + overall, now + search)
        if not math.isfinite(self._deadline):
            raise ValueError("Deadline must be finite")
        self._remaining = max_iterations
        self._cancelled = False
        self._lock = threading.Lock()

    @classmethod
    def from_configuration(cls, configuration, *, request_started_monotonic=None,
                           clock=time.monotonic):
        if type(configuration) is not PlanningConfiguration:
            raise TypeError("configuration must be PlanningConfiguration")
        return cls(overall_timeout_sec=configuration.mission_execution.overall_timeout_sec,
                   search_timeout_sec=configuration.hybrid_astar.timeout_sec,
                   max_iterations=configuration.hybrid_astar.max_iterations,
                   request_started_monotonic=request_started_monotonic,
                   clock=clock)

    def _now(self):
        return _finite(self._clock(), "monotonic clock")

    def remaining_time_sec(self) -> float:
        return max(0.0, self._deadline - self._now())

    def remaining_iterations(self) -> int:
        with self._lock:
            return self._remaining

    def consume_iteration(self) -> bool:
        with self._lock:
            if self._cancelled or self._remaining <= 0 or self._now() >= self._deadline:
                return False
            self._remaining -= 1
            return True

    def is_cancelled(self) -> bool:
        with self._lock:
            return self._cancelled

    def is_exhausted(self) -> bool:
        with self._lock:
            return self._remaining <= 0 or self._now() >= self._deadline

    def cancel(self) -> None:
        with self._lock:
            self._cancelled = True
