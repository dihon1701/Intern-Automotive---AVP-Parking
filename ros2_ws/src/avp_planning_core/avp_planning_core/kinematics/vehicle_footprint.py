"""Vehicle footprint geometry in the map frame."""

import math

from ..models.geometry import Point2D, Polygon2D, Pose2D
from ..models.vehicle import VehicleParameters


def compute_vehicle_footprint(
    pose: Pose2D,
    vehicle_params: VehicleParameters,
    *,
    include_safety_margin: bool = True,
) -> Polygon2D:
    """Compute a rectangular footprint at a rear-axle pose.

    The returned polygon has four vertices in
    counterclockwise order in the map frame.

    No collision or containment checking is performed.
    """

    if type(pose) is not Pose2D:
        raise TypeError("pose must be a Pose2D")

    if type(vehicle_params) is not VehicleParameters:
        raise TypeError(
            "vehicle_params must be VehicleParameters"
        )

    if type(include_safety_margin) is not bool:
        raise TypeError(
            "include_safety_margin must be a bool"
        )

    margin = (
        vehicle_params.safety_margin
        if include_safety_margin
        else 0.0
    )

    # Physical dimensions around the body center.
    half_length = vehicle_params.length / 2.0
    half_width = vehicle_params.width / 2.0

    dx = vehicle_params.body_center_offset_x
    dy = vehicle_params.body_center_offset_y

    # Rectangle bounds in the rear-axle frame.
    x_min = dx - half_length - margin
    x_max = dx + half_length + margin

    y_min = dy - half_width - margin
    y_max = dy + half_width + margin

    # Counterclockwise local vertices.
    local_vertices = (
        (x_min, y_min),
        (x_max, y_min),
        (x_max, y_max),
        (x_min, y_max),
    )

    cos_yaw = math.cos(pose.yaw)
    sin_yaw = math.sin(pose.yaw)

    # Transform local vertices into the map frame.
    map_vertices = tuple(
        Point2D(
            x=(
                pose.x
                + u * cos_yaw
                - v * sin_yaw
            ),
            y=(
                pose.y
                + u * sin_yaw
                + v * cos_yaw
            ),
        )
        for u, v in local_vertices
    )

    return Polygon2D(map_vertices)
