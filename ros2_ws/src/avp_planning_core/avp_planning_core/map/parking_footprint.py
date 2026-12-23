"""Static footprint containment for parking areas."""

from shapely.geometry import Polygon

from ..models.geometry import Pose2D
from ..models.map_context import ParkingArea
from ..models.vehicle import VehicleParameters

from ..kinematics.vehicle_footprint import (
    compute_vehicle_footprint,
)

from .parking_geometry import _parking_polygon


def validate_parking_footprint(
    parking_area: ParkingArea,
    pose: Pose2D,
    vehicle_params: VehicleParameters,
) -> bool:
    """Check full safety-footprint containment.

    Boundary contact is allowed.

    Invalid input geometry raises an exception.
    A valid footprint extending outside the parking
    polygon returns False.

    This is a static geometric check only.
    """

    if type(parking_area) is not ParkingArea:
        raise TypeError(
            "parking_area must be a ParkingArea"
        )

    # Reuse the approved rectangle validation.
    parking_polygon = _parking_polygon(
        parking_area.boundary
    )

    footprint = compute_vehicle_footprint(
        pose,
        vehicle_params,
        include_safety_margin=True,
    )

    footprint_polygon = Polygon(
        [
            (point.x, point.y)
            for point in footprint.exterior
        ]
    )

    if (
        footprint_polygon.is_empty
        or not footprint_polygon.is_valid
        or footprint_polygon.area <= 0.0
    ):
        raise ValueError(
            "Invalid vehicle footprint geometry"
        )

    return bool(
        parking_polygon.covers(
            footprint_polygon
        )
    )
