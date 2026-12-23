"""Structured mission resolution failure."""
from ..models.errors import PlanningError


class MissionResolutionError(Exception):
    """Expose the approved PlanningError through an exception."""

    def __init__(self, error: PlanningError):
        if type(error) is not PlanningError:
            raise TypeError("error must be a PlanningError")
        self.error = error
        super().__init__(error.message)
