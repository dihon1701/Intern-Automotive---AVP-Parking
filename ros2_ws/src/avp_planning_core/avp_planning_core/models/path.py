"""Motion path data models for AVP planning."""

import math

from dataclasses import dataclass

from .enums import MovementDirection
from .geometry import Pose2D


def _finite_float(value, name: str) -> float:
    """Validate and normalize a built-in numeric value."""

    if type(value) not in (int, float):
        raise TypeError(
            f"{name} must be a built-in int or float"
        )

    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(
            f"{name} must be finite"
        ) from exc

    if not math.isfinite(result):
        raise ValueError(
            f"{name} must be finite"
        )

    return result


@dataclass(frozen=True, slots=True)
class PathPoint:
    """A motion path point at the rear axle center.

    Direction and curvature describe the outgoing
    segment starting at this point.

    Curvature is steering curvature, independent
    of the forward/reverse movement direction.

    Accumulated distance is absolute arc length.
    """

    pose: Pose2D
    direction: MovementDirection
    curvature: float
    accumulated_distance_m: float

    def __post_init__(self) -> None:

        if type(self.pose) is not Pose2D:
            raise TypeError(
                "pose must be a Pose2D"
            )

        if type(self.direction) is not MovementDirection:
            raise TypeError(
                "direction must be a MovementDirection"
            )

        curvature = _finite_float(
            self.curvature,
            "curvature",
        )

        distance = _finite_float(
            self.accumulated_distance_m,
            "accumulated_distance_m",
        )

        if distance < 0.0:
            raise ValueError(
                "accumulated_distance_m "
                "must be non-negative"
            )

        if (
            self.direction is MovementDirection.STATIONARY
            and curvature != 0.0
        ):
            raise ValueError(
                "A stationary path point "
                "must have zero curvature"
            )

        object.__setattr__(
            self, "curvature", curvature
        )

        object.__setattr__(
            self, "accumulated_distance_m", distance
        )


@dataclass(frozen=True, slots=True)
class PlanningPath:
    """Immutable sequence of motion path points.

    An empty path represents no motion path result.

    A single stationary point represents a
    zero-length path candidate.

    Moving points describe outgoing segments.
    The final point is a stationary sentinel.
    """

    points: tuple[PathPoint, ...]

    def __post_init__(self) -> None:

        if type(self.points) is not tuple:
            raise TypeError(
                "points must be a tuple"
            )

        if not all(
            type(point) is PathPoint
            for point in self.points
        ):
            raise TypeError(
                "All points must be PathPoint objects"
            )

        if not self.points:
            return

        first = self.points[0]
        last = self.points[-1]

        if first.accumulated_distance_m != 0.0:
            raise ValueError(
                "The first point must have "
                "zero accumulated distance"
            )

        if last.direction is not MovementDirection.STATIONARY:
            raise ValueError(
                "The final point must be stationary"
            )

        if last.curvature != 0.0:
            raise ValueError(
                "The final point must have zero curvature"
            )

        for point in self.points[:-1]:

            if point.direction is MovementDirection.STATIONARY:
                raise ValueError(
                    "Only the final point may be stationary"
                )

        for previous, current in zip(
            self.points,
            self.points[1:],
        ):
            if (
                current.accumulated_distance_m
                <= previous.accumulated_distance_m
            ):
                raise ValueError(
                    "Accumulated distance must "
                    "increase strictly"
                )

    @property
    def length_m(self) -> float:
        """Total absolute path length in meters."""

        if not self.points:
            return 0.0

        return self.points[-1].accumulated_distance_m
