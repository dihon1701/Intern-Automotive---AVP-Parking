"""Determine parking occupancy from static obstacle geometry."""

import math

from shapely.errors import GEOSException
from shapely.geometry import Polygon

from ..models.enums import ParkingOccupancy
from ..models.geometry import Polygon2D
from ..models.map_context import ParkingArea
from ..models.obstacles import StaticObstacle


OCCUPANCY_AREA_TOLERANCE_M2 = 1e-9


def _validated_polygon(
    boundary: Polygon2D,
) -> Polygon:
    """Convert a boundary into a valid Shapely polygon."""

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
            "Invalid polygon geometry"
        )

    return polygon


def compute_parking_occupancy(
    parking_area: ParkingArea,
    static_obstacles: tuple[StaticObstacle, ...],
) -> ParkingOccupancy:
    """Determine occupancy using physical polygon overlap.

    FREE:
        All obstacle intersection areas are less than
        or equal to the occupancy area tolerance.

    OCCUPIED:
        At least one obstacle intersection area exceeds
        the occupancy area tolerance.

    UNKNOWN:
        Parking or obstacle geometry is invalid, or a
        geometric operation cannot be completed.

    Boundary-only contact does not imply occupancy.

    All obstacle geometries are validated before an
    occupancy result is returned.

    An empty tuple represents a known empty static
    obstacle collection, not missing environment data.

    Invalid argument types raise TypeError.
    """

    if type(parking_area) is not ParkingArea:
        raise TypeError(
            "parking_area must be a ParkingArea"
        )

    if type(static_obstacles) is not tuple:
        raise TypeError(
            "static_obstacles must be a tuple"
        )

    if not all(
        type(obstacle) is StaticObstacle
        for obstacle in static_obstacles
    ):
        raise TypeError(
            "All static_obstacles entries must be "
            "StaticObstacle objects"
        )

    try:

        parking_polygon = _validated_polygon(
            parking_area.boundary
        )

        # Validate all obstacle geometries before
        # classifying the parking area.

        obstacle_polygons = tuple(
            _validated_polygon(
                obstacle.boundary
            )
            for obstacle in static_obstacles
        )

        occupied = False

        for obstacle_polygon in obstacle_polygons:

            if not parking_polygon.intersects(
                obstacle_polygon
            ):
                continue

            overlap_area = parking_polygon.intersection(
                obstacle_polygon
            ).area

            if not math.isfinite(overlap_area):
                return ParkingOccupancy.UNKNOWN

            if (
                overlap_area
                > OCCUPANCY_AREA_TOLERANCE_M2
            ):
                occupied = True

        if occupied:
            return ParkingOccupancy.OCCUPIED

        return ParkingOccupancy.FREE

    except (ValueError, GEOSException):

        return ParkingOccupancy.UNKNOWN
