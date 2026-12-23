"""Rear-axle goal pose computation for parking areas."""

import math

from ..models.enums import ParkingMode
from ..models.geometry import Pose2D
from ..models.map_context import ParkingArea
from ..models.vehicle import VehicleParameters

from .parking_geometry import compute_parking_center


def compute_parking_goal_pose(
    parking_area: ParkingArea,
    vehicle_params: VehicleParameters,
    parking_mode: ParkingMode,
) -> Pose2D:
    """Compute a centered parking goal at the rear axle.

    The parking area must have validated geometry
    and inward orientation.

    FORWARD:
        Vehicle heading points into the parking area.

    REVERSE:
        Vehicle heading points toward the entrance.

    This function computes the geometric target only.
    Footprint containment, occupancy, collision and
    maneuver feasibility are checked separately.
    """

    if type(parking_area) is not ParkingArea:
        raise TypeError(
            "parking_area must be a ParkingArea"
        )

    if type(vehicle_params) is not VehicleParameters:
        raise TypeError(
            "vehicle_params must be VehicleParameters"
        )

    if type(parking_mode) is not ParkingMode:
        raise TypeError(
            "parking_mode must be a ParkingMode"
        )

    # 1. Compute parking polygon centroid.
    center = compute_parking_center(
        parking_area.boundary
    )

    # 2. Select the final vehicle orientation.
    if parking_mode is ParkingMode.FORWARD:
        yaw = parking_area.inward_yaw

    else:
        yaw = parking_area.inward_yaw + math.pi

    # Reuse the approved angle normalization.
    yaw = Pose2D(
        0.0,
        0.0,
        yaw,
    ).yaw

    # 3. Rear-axle to body-center offset.
    dx = vehicle_params.body_center_offset_x
    dy = vehicle_params.body_center_offset_y

    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)

    # 4. Transform the offset into the map frame.
    offset_x = (
        dx * cos_yaw
        - dy * sin_yaw
    )

    offset_y = (
        dx * sin_yaw
        + dy * cos_yaw
    )

    # 5. Place the vehicle body center at the
    #    parking polygon centroid.
    goal_x = center.x - offset_x
    goal_y = center.y - offset_y

    return Pose2D(
        x=goal_x,
        y=goal_y,
        yaw=yaw,
    )
