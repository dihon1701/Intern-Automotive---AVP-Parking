"""Immutable two-dimensional geometry data models."""

from dataclasses import dataclass
import math


def _finite_float(value: object, field_name: str) -> float:
    """Validate a built-in numeric value and return a finite float."""
    if type(value) not in (int, float):
        raise TypeError(
            f"{field_name} must be a built-in int or float"
        )

    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(
            f"{field_name} must be representable as a finite float"
        ) from exc

    if not math.isfinite(result):
        raise ValueError(
            f"{field_name} must be finite"
        )

    return result


@dataclass(frozen=True, slots=True)
class Point2D:
    """A two-dimensional Cartesian point, expressed in meters."""

    x: float
    y: float

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "x", _finite_float(self.x, "x")
        )
        object.__setattr__(
            self, "y", _finite_float(self.y, "y")
        )


@dataclass(frozen=True, slots=True)
class Pose2D:
    """A Cartesian position and counterclockwise heading in radians."""

    x: float
    y: float
    yaw: float

    def __post_init__(self) -> None:
        x = _finite_float(self.x, "x")
        y = _finite_float(self.y, "y")
        yaw = _finite_float(self.yaw, "yaw")

        normalized_yaw = math.remainder(yaw, math.tau)

        if normalized_yaw >= math.pi:
            normalized_yaw = -math.pi

        if normalized_yaw == 0.0:
            normalized_yaw = 0.0

        object.__setattr__(self, "x", x)
        object.__setattr__(self, "y", y)
        object.__setattr__(
            self, "yaw", normalized_yaw
        )


def _validate_ring(
    ring: tuple[Point2D, ...],
    field_name: str,
) -> None:
    """Validate ring structure without geometric repair."""
    if type(ring) is not tuple:
        raise TypeError(
            f"{field_name} must be a tuple"
        )

    for index, point in enumerate(ring):
        if type(point) is not Point2D:
            raise TypeError(
                f"{field_name}[{index}] must be a Point2D"
            )

    if len(set(ring)) < 3:
        raise ValueError(
            f"{field_name} must contain at least "
            "three distinct Point2D vertices"
        )


@dataclass(frozen=True, slots=True)
class Polygon2D:
    """A polygon representation with structural validation only.

    Ring order, winding, and closure are preserved. Geometric
    validity must be checked before use in map or collision
    processing.
    """

    exterior: tuple[Point2D, ...]
    holes: tuple[tuple[Point2D, ...], ...] = ()

    def __post_init__(self) -> None:
        _validate_ring(self.exterior, "exterior")

        if type(self.holes) is not tuple:
            raise TypeError(
                "holes must be a tuple"
            )

        for index, ring in enumerate(self.holes):
            _validate_ring(
                ring, f"holes[{index}]"
            )
