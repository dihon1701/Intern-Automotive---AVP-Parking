"""Transition pose candidate generation interface."""

from __future__ import annotations

from typing import Protocol

from ..collision.collision_checker import CollisionChecker
from ..models.route import ReferencePath
from ..models.transition import TransitionCandidate
from ..planning.budget import PlanningBudget
from ..models.planning_request import PlanningRequest


class TransitionPoseGenerator(Protocol):
    """Generate transition candidates for road/parking planning.

    Candidate generation does not certify the feasibility
    of a complete parking or unparking path.

    Implementations must respect the mission context,
    shared planning budget and collision constraints.
    """

    def generate(
        self,
        request: PlanningRequest,
        reference_path: ReferencePath,
        collision_checker: CollisionChecker,
        budget: PlanningBudget,
    ) -> tuple[TransitionCandidate, ...]:
        """Return candidate transition poses.

        An empty tuple means no candidate was returned.
        Detailed termination diagnostics are finalized
        with the concrete implementation.
        """
        ...
