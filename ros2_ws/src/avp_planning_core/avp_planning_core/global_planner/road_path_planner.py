"""Road segment planning interface."""

from __future__ import annotations

from typing import Protocol

from ..models.route import ReferencePath
from ..models.transition import TransitionCandidate
from ..planning.budget import PlanningBudget
from ..planning.search_result import SearchResult
from ..models.planning_request import PlanningRequest


class RoadPathPlanner(Protocol):
    """Plan the road segment for the resolved mission.

    Implementations use the global reference path,
    selected transition and shared planning budget.

    Concrete road path planning is deferred to PP04.
    """

    def plan(
        self,
        request: PlanningRequest,
        reference_path: ReferencePath,
        transition: TransitionCandidate,
        budget: PlanningBudget,
    ) -> SearchResult:
        """Plan the mission-dependent road segment."""
        ...
