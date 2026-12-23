"""Shared planning resource budget interface."""

from typing import Protocol


class PlanningBudget(Protocol):
    """Shared search budget for one planning request.

    Implementations own the monotonic deadline, iteration
    accounting and cooperative cancellation state.

    Candidate retries must not reset the shared budget.
    """

    def remaining_time_sec(self) -> float:
        """Return non-negative remaining search time."""
        ...

    def remaining_iterations(self) -> int:
        """Return the non-negative remaining iteration count."""
        ...

    def consume_iteration(self) -> bool:
        """Consume one iteration if resources permit.

        Return True only when the iteration is granted.
        A denied iteration must not consume resources.
        """
        ...

    def is_cancelled(self) -> bool:
        """Return whether cancellation has been requested."""
        ...

    def is_exhausted(self) -> bool:
        """Return whether search time or iterations are exhausted.

        Exhaustion is distinct from cancellation and does
        not by itself invalidate an already discovered path.
        """
        ...
