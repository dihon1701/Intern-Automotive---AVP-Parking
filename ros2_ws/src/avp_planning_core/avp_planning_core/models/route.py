"""Global route and reference path data models."""

import math

from dataclasses import dataclass

from .geometry import Pose2D


def _nonnegative_length(value, name: str) -> float:
    """Validate a finite, non-negative length."""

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

    if result < 0.0:
        raise ValueError(
            f"{name} must be non-negative"
        )

    return result


def _validate_lanelet_ids(
    lanelet_ids: tuple[int, ...],
) -> None:
    """Validate the immutable Lanelet ID sequence."""

    if type(lanelet_ids) is not tuple:
        raise TypeError(
            "lanelet_ids must be a tuple"
        )

    for lanelet_id in lanelet_ids:

        if type(lanelet_id) is not int:
            raise TypeError(
                "Lanelet IDs must be built-in integers"
            )

        if lanelet_id == 0:
            raise ValueError(
                "Lanelet ID must not be zero"
            )


@dataclass(frozen=True, slots=True)
class GlobalRoute:
    """Topological route through Lanelet2 lanelets.

    Lanelet IDs are preserved in traversal order.

    This model does not verify map connectivity
    or compute route length.
    """

    lanelet_ids: tuple[int, ...]
    route_length_m: float

    def __post_init__(self) -> None:

        _validate_lanelet_ids(self.lanelet_ids)

        length = _nonnegative_length(
            self.route_length_m,
            "route_length_m",
        )

        if not self.lanelet_ids and length != 0.0:
            raise ValueError(
                "An empty route must have zero length"
            )

        object.__setattr__(
            self, "route_length_m", length
        )


@dataclass(frozen=True, slots=True)
class ReferencePath:
    """Geometric reference path from global planning.

    Lanelet IDs describe route provenance and
    are not required to correspond one-to-one
    with the reference poses.

    This path is not a kinematically validated
    motion path.
    """

    poses: tuple[Pose2D, ...]
    lanelet_ids: tuple[int, ...]
    length_m: float

    def __post_init__(self) -> None:

        if type(self.poses) is not tuple:
            raise TypeError(
                "poses must be a tuple"
            )

        if not all(
            type(pose) is Pose2D
            for pose in self.poses
        ):
            raise TypeError(
                "All poses must be Pose2D objects"
            )

        _validate_lanelet_ids(self.lanelet_ids)

        length = _nonnegative_length(
            self.length_m,
            "length_m",
        )

        if len(self.poses) <= 1 and length != 0.0:
            raise ValueError(
                "A reference path with fewer than "
                "two poses must have zero length"
            )

        object.__setattr__(
            self, "length_m", length
        )
