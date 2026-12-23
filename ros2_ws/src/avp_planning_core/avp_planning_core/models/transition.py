"""Immutable transition candidate data model.

Candidate generation and ranking algorithms
are implemented separately in PP04.
"""

import math

from dataclasses import dataclass

from .geometry import Pose2D


def _finite_float(value, name: str) -> float:

    if type(value) not in (int, float):
        raise TypeError(f"{name} must be numeric")

    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(
            f"{name} must be finite"
        ) from exc

    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")

    return 0.0 if result == 0.0 else result


@dataclass(frozen=True, slots=True)
class TransitionCandidate:
    """Candidate transition pose between planning segments.

    Lower priority_score means higher priority.

    This model does not establish route membership,
    collision safety or transition feasibility.
    """

    candidate_id: str
    pose: Pose2D
    lanelet_id: int
    route_distance_m: float
    priority_score: float

    def __post_init__(self) -> None:

        if type(self.candidate_id) is not str:
            raise TypeError(
                "candidate_id must be a string"
            )

        if not self.candidate_id.strip():
            raise ValueError(
                "candidate_id must not be empty"
            )

        if type(self.pose) is not Pose2D:
            raise TypeError(
                "pose must be a Pose2D"
            )

        if type(self.lanelet_id) is not int:
            raise TypeError(
                "lanelet_id must be an integer"
            )

        if self.lanelet_id == 0:
            raise ValueError(
                "lanelet_id must not be zero"
            )

        distance = _finite_float(
            self.route_distance_m,
            "route_distance_m",
        )

        if distance < 0.0:
            raise ValueError(
                "route_distance_m must be non-negative"
            )

        object.__setattr__(
            self,
            "route_distance_m",
            distance,
        )

        object.__setattr__(
            self,
            "priority_score",
            _finite_float(
                self.priority_score,
                "priority_score",
            ),
        )
