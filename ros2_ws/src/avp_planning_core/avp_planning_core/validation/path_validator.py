"""Final geometric path validation interface."""

from __future__ import annotations

from typing import Protocol

from ..models.path import PlanningPath
from ..models.validation import PathValidationResult
from ..models.planning_request import PlanningRequest


class PathValidator(Protocol):
    """Validate a path against mandatory planning checks.

    Implementations must use the corresponding request
    context and validated configuration.

    This interface preserves the existing design contract.

    Route provenance and exact validation identity binding
    remain deferred to PP04 and PP08.

    Structural result validity alone does not authorize
    ROS publication.
    """

    def validate(
        self,
        request: PlanningRequest,
        path: PlanningPath,
    ) -> PathValidationResult:
        """Evaluate the mandatory validation checks."""
        ...
