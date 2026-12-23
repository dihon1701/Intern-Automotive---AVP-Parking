"""AVP planning pipeline orchestration interface."""

from __future__ import annotations

from typing import Protocol

from ..map.map_repository import MapRepository
from ..models.planning_result import PlanningResult
from .budget import PlanningBudget
from ..models.planning_request import PlanningRequest


class PlanningPipeline(Protocol):
    """Coordinate the AVP planning modules.

    Implementations operate on the resolved request and
    repository-owned map resources.

    The same planning budget must be shared across
    planning modules and candidate attempts.

    Implementations must respect cancellation and timeout.

    Recoverable candidate failures may permit another
    candidate attempt within the remaining budget.

    Successful results must satisfy the final path
    validation contract.

    Structural result validity alone does not authorize
    publication.

    ROS publication and mission lifecycle management
    remain outside this interface.

    Concrete orchestration is deferred to the relevant
    algorithm implementation milestones.
    """

    def plan(
        self,
        request: PlanningRequest,
        map_repository: MapRepository,
        budget: PlanningBudget,
    ) -> PlanningResult:
        """Plan the requested parking or unparking mission."""
        ...
