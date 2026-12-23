"""Immutable map context models for AVP planning."""

import math
import re

from dataclasses import dataclass

from .geometry import (
    Point2D,
    Pose2D,
    Polygon2D,
)

from .obstacles import StaticObstacle


def _nonempty_string(value, name: str) -> None:

    if type(value) is not str:
        raise TypeError(
            f"{name} must be a string"
        )

    if not value.strip():
        raise ValueError(
            f"{name} must not be empty"
        )


def _finite_float(value, name: str) -> float:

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


def _validate_id(value, name: str) -> None:

    if type(value) is not int:
        raise TypeError(
            f"{name} must be a built-in integer"
        )

    if value == 0:
        raise ValueError(
            f"{name} must not be zero"
        )


def _validate_id_tuple(values, name: str) -> None:

    if type(values) is not tuple:
        raise TypeError(
            f"{name} must be a tuple"
        )

    for value in values:
        _validate_id(value, name)

    if len(set(values)) != len(values):
        raise ValueError(
            f"{name} must contain unique IDs"
        )


def _validate_tuple(values, item_type, name: str) -> None:

    if type(values) is not tuple:
        raise TypeError(
            f"{name} must be a tuple"
        )

    if not all(
        type(value) is item_type
        for value in values
    ):
        raise TypeError(
            f"All {name} entries must be "
            f"{item_type.__name__} objects"
        )


def _validate_sha256(value, name: str) -> None:

    if type(value) is not str:
        raise TypeError(
            f"{name} must be a string"
        )

    if re.fullmatch(r"[0-9a-f]{64}", value) is None:
        raise ValueError(
            f"{name} must be a lowercase SHA256 digest"
        )


@dataclass(frozen=True, slots=True)
class ParkingArea:
    """Parking area geometry and approach information.

    inward_yaw points from the entrance into the
    parking area.

    Entrance geometry and parking area topology
    are validated by the map processing module.
    """

    area_id: int
    parking_id: str
    boundary: Polygon2D
    entrance: tuple[Point2D, Point2D]
    inward_yaw: float
    approach_lanelet_ids: tuple[int, ...]

    def __post_init__(self) -> None:

        _validate_id(
            self.area_id,
            "area_id",
        )

        _nonempty_string(
            self.parking_id,
            "parking_id",
        )

        if type(self.boundary) is not Polygon2D:
            raise TypeError(
                "boundary must be a Polygon2D"
            )

        _validate_tuple(
            self.entrance,
            Point2D,
            "entrance",
        )

        if len(self.entrance) != 2:
            raise ValueError(
                "entrance must contain exactly two points"
            )

        if self.entrance[0] == self.entrance[1]:
            raise ValueError(
                "Entrance endpoints must be distinct"
            )

        # Reuse the approved yaw normalization.
        normalized_yaw = Pose2D(
            0.0,
            0.0,
            self.inward_yaw,
        ).yaw

        object.__setattr__(
            self,
            "inward_yaw",
            normalized_yaw,
        )

        _validate_id_tuple(
            self.approach_lanelet_ids,
            "approach_lanelet_ids",
        )


@dataclass(frozen=True, slots=True)
class DrivableRegion:
    """Collection of polygonal drivable regions.

    The polygons are not merged or repaired here.
    Geometric union and coverage operations belong
    to the map and collision checking modules.
    """

    polygons: tuple[Polygon2D, ...]

    def __post_init__(self) -> None:

        _validate_tuple(
            self.polygons,
            Polygon2D,
            "polygons",
        )


@dataclass(frozen=True, slots=True)
class MapMetadata:
    """Map identity and coordinate projection metadata."""

    map_id: str
    map_version: str
    map_sha256: str
    frame_id: str
    projection_type: str

    origin_latitude: float
    origin_longitude: float
    origin_altitude: float

    def __post_init__(self) -> None:

        for name in (
            "map_id",
            "map_version",
            "frame_id",
            "projection_type",
        ):
            _nonempty_string(
                getattr(self, name),
                name,
            )

        _validate_sha256(
            self.map_sha256,
            "map_sha256",
        )

        latitude = _finite_float(
            self.origin_latitude,
            "origin_latitude",
        )

        longitude = _finite_float(
            self.origin_longitude,
            "origin_longitude",
        )

        altitude = _finite_float(
            self.origin_altitude,
            "origin_altitude",
        )

        if not -90.0 <= latitude <= 90.0:
            raise ValueError(
                "origin_latitude is outside [-90, 90]"
            )

        if not -180.0 <= longitude <= 180.0:
            raise ValueError(
                "origin_longitude is outside [-180, 180]"
            )

        object.__setattr__(
            self, "origin_latitude", latitude
        )

        object.__setattr__(
            self, "origin_longitude", longitude
        )

        object.__setattr__(
            self, "origin_altitude", altitude
        )


@dataclass(frozen=True, slots=True)
class MapContext:
    """Immutable planning environment snapshot.

    Lanelet2 maps and routing graphs are managed
    separately by the MapRepository.

    Road and maneuver regions are stored separately
    from parking areas. Mission-specific authorized
    parking areas are resolved outside this model.
    """

    metadata: MapMetadata
    lanelet_ids: tuple[int, ...]
    parking_areas: tuple[ParkingArea, ...]

    road_region: DrivableRegion
    maneuver_region: DrivableRegion

    static_obstacles: tuple[StaticObstacle, ...]

    scenario_id: str
    scenario_sha256: str

    def __post_init__(self) -> None:

        if type(self.metadata) is not MapMetadata:
            raise TypeError(
                "metadata must be a MapMetadata"
            )

        _validate_id_tuple(
            self.lanelet_ids,
            "lanelet_ids",
        )

        _validate_tuple(
            self.parking_areas,
            ParkingArea,
            "parking_areas",
        )

        _validate_tuple(
            self.static_obstacles,
            StaticObstacle,
            "static_obstacles",
        )

        for name in (
            "road_region",
            "maneuver_region",
        ):
            if type(getattr(self, name)) is not DrivableRegion:
                raise TypeError(
                    f"{name} must be a DrivableRegion"
                )

        _nonempty_string(
            self.scenario_id,
            "scenario_id",
        )

        _validate_sha256(
            self.scenario_sha256,
            "scenario_sha256",
        )

        # Validate identity uniqueness.

        area_ids = tuple(
            area.area_id
            for area in self.parking_areas
        )

        parking_ids = tuple(
            area.parking_id
            for area in self.parking_areas
        )

        obstacle_ids = tuple(
            obstacle.obstacle_id
            for obstacle in self.static_obstacles
        )

        if len(set(area_ids)) != len(area_ids):
            raise ValueError(
                "Duplicate parking area IDs"
            )

        if len(set(parking_ids)) != len(parking_ids):
            raise ValueError(
                "Duplicate parking identifiers"
            )

        if len(set(obstacle_ids)) != len(obstacle_ids):
            raise ValueError(
                "Duplicate obstacle identifiers"
            )

        # Validate internal references.

        known_lanelets = set(self.lanelet_ids)
        known_parking = set(parking_ids)

        for area in self.parking_areas:

            if not set(
                area.approach_lanelet_ids
            ).issubset(known_lanelets):
                raise ValueError(
                    f"Unknown approach lanelet "
                    f"in parking area {area.parking_id}"
                )

        for obstacle in self.static_obstacles:

            if (
                obstacle.parking_id is not None
                and obstacle.parking_id not in known_parking
            ):
                raise ValueError(
                    f"Unknown parking identifier "
                    f"for obstacle {obstacle.obstacle_id}"
                )
