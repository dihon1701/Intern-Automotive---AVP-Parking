"""Static obstacle data models for AVP planning."""

from dataclasses import dataclass

from .enums import ObstacleType
from .geometry import Polygon2D


def _validate_identifier(value, name: str) -> None:
    """Validate a non-empty string identifier."""

    if type(value) is not str:
        raise TypeError(
            f"{name} must be a string"
        )

    if not value.strip():
        raise ValueError(
            f"{name} must not be empty"
        )


@dataclass(frozen=True, slots=True)
class StaticObstacle:
    """Physical boundary of a static obstacle.

    The boundary does not include the ego
    vehicle safety margin.

    parking_id optionally associates an obstacle
    with a parking area.
    """

    obstacle_id: str
    boundary: Polygon2D
    obstacle_type: ObstacleType
    parking_id: str | None = None

    def __post_init__(self) -> None:

        _validate_identifier(
            self.obstacle_id,
            "obstacle_id",
        )

        if type(self.boundary) is not Polygon2D:
            raise TypeError(
                "boundary must be a Polygon2D"
            )

        if type(self.obstacle_type) is not ObstacleType:
            raise TypeError(
                "obstacle_type must be an ObstacleType"
            )

        if self.parking_id is not None:
            _validate_identifier(
                self.parking_id,
                "parking_id",
            )
