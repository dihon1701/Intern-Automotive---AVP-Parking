"""Reeds-Shepp distance and connection interface."""

from typing import Protocol

from ..models.enums import MotionPolicy
from ..models.geometry import Pose2D
from ..models.path import PlanningPath
from ..planning.budget import PlanningBudget


class ReedsSheppPlanner(Protocol):
    """Geometric distance and analytic connection interface.

    Implementations use validated vehicle turning limits.

    Distance estimates and returned connections have
    distinct responsibilities.

    Returned connections must respect the motion policy.
    Geometric connections do not certify collision safety.

    Heuristic admissibility and termination semantics
    are finalized with the implementation at PP07.
    """

    def distance(
        self,
        start_pose: Pose2D,
        goal_pose: Pose2D,
        motion_policy: MotionPolicy,
        budget: PlanningBudget,
    ) -> float:
        """Return a distance estimate for the search heuristic."""
        ...

    def connect(
        self,
        start_pose: Pose2D,
        goal_pose: Pose2D,
        motion_policy: MotionPolicy,
        budget: PlanningBudget,
    ) -> PlanningPath | None:
        """Return a policy-compatible geometric connection.

        None indicates that no connection was returned.
        Detailed termination diagnostics are deferred.
        """
        ...
