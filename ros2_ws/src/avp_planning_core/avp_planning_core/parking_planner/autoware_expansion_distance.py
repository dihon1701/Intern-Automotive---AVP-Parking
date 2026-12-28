"""Adaptive expansion distance following Autoware's formula."""

import math


def adaptive_expansion_distance(
    distance_to_goal_m,
    distance_to_obstacle_m,
    *,
    primitive_length_m,
    grid_resolution_m,
    wheel_base_m,
):

    for value in (
        primitive_length_m,
        grid_resolution_m,
        wheel_base_m,
    ):
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError("Invalid expansion configuration")

    for value in (
        distance_to_goal_m,
        distance_to_obstacle_m,
    ):
        if not math.isfinite(value) or value < 0.0:
            raise ValueError("Invalid expansion distance input")

    min_distance = max(
        primitive_length_m,
        1.5 * grid_resolution_m,
    )

    max_distance = max(
        0.5 * wheel_base_m,
        min_distance,
    )

    raw_distance = min(
        0.15 * distance_to_goal_m,
        0.3 * distance_to_obstacle_m,
    )

    return max(
        min_distance,
        min(raw_distance, max_distance),
    )
