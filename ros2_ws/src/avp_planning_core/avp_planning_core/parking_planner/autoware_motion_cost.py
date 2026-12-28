"""Autoware-inspired additional Hybrid A* motion costs."""

import math


def goal_lateral_distance_cost(
    pose,
    goal_pose,
    *,
    weight=5.0,
    near_goal_distance_m=3.0,
):

    if not math.isfinite(weight) or weight < 0.0:
        raise ValueError("Invalid lateral cost weight")

    if (
        not math.isfinite(near_goal_distance_m)
        or near_goal_distance_m <= 0.0
    ):
        raise ValueError("Invalid near-goal distance")

    if weight == 0.0:
        return 0.0

    dx = pose.x - goal_pose.x
    dy = pose.y - goal_pose.y

    distance_to_goal = math.hypot(dx, dy)

    if distance_to_goal > near_goal_distance_m:
        return 0.0

    # Transform the position into the goal coordinate frame.
    lateral_error = (
        -math.sin(goal_pose.yaw) * dx
        + math.cos(goal_pose.yaw) * dy
    )

    return weight * abs(lateral_error)


def vehicle_base_to_frame_distance(
    angle,
    front_m,
    rear_m,
    half_width_m,
):

    normalized = abs(
        math.remainder(angle, math.tau)
    )

    # Rectangular vehicle footprint intersection,
    # following Autoware getVehicleBaseToFrameDistance.
    if normalized < math.atan(half_width_m / front_m):

        return front_m / math.cos(normalized)

    if normalized < math.pi / 2.0:

        return half_width_m / math.sin(normalized)

    if normalized < (
        math.pi / 2.0
        + math.atan(rear_m / half_width_m)
    ):

        return half_width_m / math.cos(
            normalized - math.pi / 2.0
        )

    return rear_m / math.cos(
        math.pi - normalized
    )


def obstacle_distance_cost(
    distance_m,
    obstacle_angle_rad,
    yaw_rad,
    *,
    front_m,
    rear_m,
    half_width_m,
    weight=1.75,
    cost_free_distance_m=1.0,
):

    if weight == 0.0:
        return 0.0

    max_dimension = math.hypot(
        max(front_m, rear_m),
        half_width_m,
    )

    if distance_m > (
        max_dimension + cost_free_distance_m
    ):
        return 0.0

    base_to_frame = vehicle_base_to_frame_distance(
        yaw_rad - obstacle_angle_rad,
        front_m,
        rear_m,
        half_width_m,
    )

    vehicle_to_obstacle = max(
        distance_m - base_to_frame,
        0.0,
    )

    return weight * max(
        1.0 - vehicle_to_obstacle / cost_free_distance_m,
        0.0,
    )
