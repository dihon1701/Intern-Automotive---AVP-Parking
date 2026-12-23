"""Generate static obstacle geometry from an AVP scenario."""

import math

from shapely.geometry import Polygon

from ..models.enums import ObstacleType
from ..models.geometry import Polygon2D
from ..models.map_context import ParkingArea
from ..models.obstacles import StaticObstacle
from ..models.scenario import ScenarioConfig
from ..models.vehicle import VehicleParameters

from ..kinematics.vehicle_footprint import (
    compute_vehicle_footprint,
)

from .parking_goal import (
    compute_parking_goal_pose,
)


def _validated_polygon(
    boundary: Polygon2D,
    context: str,
) -> Polygon:
    """Convert Polygon2D into a valid Shapely polygon."""

    if type(boundary) is not Polygon2D:
        raise TypeError(
            f"{context}: boundary must be a Polygon2D"
        )

    polygon = Polygon(
        shell=[
            (point.x, point.y)
            for point in boundary.exterior
        ],
        holes=[
            [
                (point.x, point.y)
                for point in ring
            ]
            for ring in boundary.holes
        ],
    )

    if (
        polygon.is_empty
        or not polygon.is_valid
        or not math.isfinite(polygon.area)
        or polygon.area <= 0.0
    ):
        raise ValueError(
            f"{context}: invalid polygon geometry"
        )

    return polygon


def generate_static_obstacles(
    scenario: ScenarioConfig,
    parking_areas: tuple[ParkingArea, ...],
    vehicle_params: VehicleParameters,
    *,
    map_id: str,
) -> tuple[StaticObstacle, ...]:
    """Generate physical static obstacles for a scenario.

    Parked vehicles reuse the parking goal pose and
    vehicle footprint algorithms.

    Ego vehicle safety margins are not applied to
    obstacle boundaries.

    Results preserve scenario declaration order:
    parked vehicles first, then fixed obstacles.

    Invalid scenario references or polygon geometry
    raise an exception instead of returning partial data.
    """

    if type(scenario) is not ScenarioConfig:
        raise TypeError(
            "scenario must be a ScenarioConfig"
        )

    if type(parking_areas) is not tuple:
        raise TypeError(
            "parking_areas must be a tuple"
        )

    if not all(
        type(area) is ParkingArea
        for area in parking_areas
    ):
        raise TypeError(
            "All parking_areas entries must be "
            "ParkingArea objects"
        )

    if type(vehicle_params) is not VehicleParameters:
        raise TypeError(
            "vehicle_params must be VehicleParameters"
        )

    if type(map_id) is not str:
        raise TypeError(
            "map_id must be a string"
        )

    if not map_id.strip():
        raise ValueError(
            "map_id must not be empty"
        )

    if scenario.map_id != map_id:
        raise ValueError(
            f"Scenario map ID mismatch: "
            f"{scenario.map_id!r} != {map_id!r}"
        )

    # Build a lookup table for parking areas.

    parking_by_id = {}

    for area in parking_areas:

        if area.parking_id in parking_by_id:
            raise ValueError(
                f"Duplicate parking area ID: "
                f"{area.parking_id}"
            )

        parking_by_id[area.parking_id] = area

    obstacles = []

    # --------------------------------------------------------
    # 1. Parked vehicle generation
    # --------------------------------------------------------

    for spec in scenario.parked_vehicles:

        if spec.parking_id not in parking_by_id:
            raise ValueError(
                f"{spec.obstacle_id}: "
                f"unknown parking ID {spec.parking_id!r}"
            )

        parking_area = parking_by_id[
            spec.parking_id
        ]

        # Reuse the approved rear-axle goal pose algorithm.

        pose = compute_parking_goal_pose(
            parking_area,
            vehicle_params,
            spec.parking_mode,
        )

        # Generate physical geometry only.

        boundary = compute_vehicle_footprint(
            pose,
            vehicle_params,
            include_safety_margin=False,
        )

        parking_polygon = _validated_polygon(
            parking_area.boundary,
            f"Parking area {spec.parking_id}",
        )

        vehicle_polygon = _validated_polygon(
            boundary,
            spec.obstacle_id,
        )

        # Boundary contact is allowed for containment.

        if not parking_polygon.covers(
            vehicle_polygon
        ):
            raise ValueError(
                f"{spec.obstacle_id}: physical footprint "
                f"is not contained in parking area "
                f"{spec.parking_id}"
            )

        obstacles.append(
            StaticObstacle(
                obstacle_id=spec.obstacle_id,
                boundary=boundary,
                obstacle_type=ObstacleType.PARKED_VEHICLE,
                parking_id=spec.parking_id,
            )
        )

    # --------------------------------------------------------
    # 2. Fixed obstacle generation
    # --------------------------------------------------------

    for spec in scenario.fixed_obstacles:

        _validated_polygon(
            spec.boundary,
            spec.obstacle_id,
        )

        obstacles.append(
            StaticObstacle(
                obstacle_id=spec.obstacle_id,
                boundary=spec.boundary,
                obstacle_type=ObstacleType.FIXED_OBSTACLE,
                parking_id=None,
            )
        )

    return tuple(obstacles)
