"""Hybrid A* search interface."""

from typing import Protocol

from ..config.configuration import (
    HybridAStarConfig,
    PlanningConstraints,
)

from ..models.geometry import Pose2D
from ..planning.budget import PlanningBudget
from ..planning.search_result import SearchResult


class HybridAStarPlanner(Protocol):
    """Kinematically constrained path search interface.

    Implementations use validated configuration,
    vehicle kinematics and context-bound collision checking.

    Reeds-Shepp heuristic and analytic expansion are
    controlled by configuration.

    Motion policy and shared search budget must be respected.

    Concrete Hybrid A* search is deferred to PP06.
    """

    def plan(
        self,
        start_pose: Pose2D,
        goal_pose: Pose2D,
        constraints: PlanningConstraints,
        config: HybridAStarConfig,
        budget: PlanningBudget,
    ) -> SearchResult:
        """Search for a feasible geometric path."""
        ...
