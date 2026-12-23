"""Parking and unparking segment planning interface."""

from __future__ import annotations

from typing import Protocol

from ..models.transition import TransitionCandidate
from ..planning.budget import PlanningBudget
from ..planning.search_result import SearchResult
from ..models.planning_request import PlanningRequest


class ParkingPlanner(Protocol):
    """Plan a parking or unparking maneuver segment.

    Implementations coordinate the search algorithm,
    vehicle kinematics and context-bound collision checking.

    Motion policy and shared budget must be respected.

    Concrete parking and unparking planning are deferred
    to PP08 and PP09.
    """

    def plan(
        self,
        request: PlanningRequest,
        transition: TransitionCandidate,
        budget: PlanningBudget,
    ) -> SearchResult:
        """Plan the mission-dependent maneuver segment."""
        ...
