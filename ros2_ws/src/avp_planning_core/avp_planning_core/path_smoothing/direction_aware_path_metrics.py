"""Direction-aware path quality metrics.

Preserve existing S8 global quality metrics.

Separately measure steering and curvature variation within
direction runs and at direction-change cusps.
"""

import math

from ..models.enums import MovementDirection
from ..models.path import PlanningPath

from .direction_aware_arc_geometry import (
    split_direction_runs,
)

from .path_metrics import (
    QUALITY_KEYS,
    STEERING_COUNT_THRESHOLD_DEG,
    STEERING_COUNT_EPS,
    path_metrics,
    quality_improved,
)


def direction_aware_path_metrics(path, wheelbase):
    """Return legacy metrics and direction-aware diagnostics."""

    if type(path) is not PlanningPath:
        raise TypeError(
            "Expected PlanningPath"
        )

    if (
        type(wheelbase) not in (int, float)
        or not math.isfinite(wheelbase)
        or wheelbase <= 0.0
    ):
        raise ValueError(
            "Invalid wheelbase"
        )

    runs = split_direction_runs(path)

    result = path_metrics(
        path,
        wheelbase,
    )

    run_details = []

    forward_length = 0.0
    reverse_length = 0.0

    for index, run in enumerate(runs):

        direction = run.points[0].direction

        metrics = path_metrics(
            run,
            wheelbase,
        )

        run_details.append({
            "run_index": index,
            "direction": direction.name,
            **metrics,
        })

        if direction is MovementDirection.FORWARD:

            forward_length += run.length_m

        elif direction is MovementDirection.REVERSE:

            reverse_length += run.length_m

        else:

            raise ValueError(
                "Invalid direction run"
            )

    cusp_details = []

    for index in range(
        1,
        len(path.points)-1,
    ):

        incoming = path.points[index-1]
        outgoing = path.points[index]

        if incoming.direction is outgoing.direction:
            continue

        incoming_steering = math.degrees(
            math.atan(
                wheelbase * incoming.curvature
            )
        )

        outgoing_steering = math.degrees(
            math.atan(
                wheelbase * outgoing.curvature
            )
        )

        cusp_details.append({
            "point_index": index,

            "distance_m":
                outgoing.accumulated_distance_m,

            "previous_direction":
                incoming.direction.name,

            "next_direction":
                outgoing.direction.name,

            "x": outgoing.pose.x,
            "y": outgoing.pose.y,
            "yaw_rad": outgoing.pose.yaw,

            "incoming_curvature":
                incoming.curvature,

            "outgoing_curvature":
                outgoing.curvature,

            "curvature_jump": abs(
                outgoing.curvature
                - incoming.curvature
            ),

            "incoming_steering_deg":
                incoming_steering,

            "outgoing_steering_deg":
                outgoing_steering,

            "steering_jump_deg": abs(
                outgoing_steering
                - incoming_steering
            ),
        })

    result.update({
        "forward_length_m":
            forward_length,

        "reverse_length_m":
            reverse_length,

        "direction_changes":
            len(cusp_details),

        "direction_run_count":
            len(runs),

        "direction_sequence": tuple(
            d["direction"]
            for d in run_details
        ),

        "in_run_max_curvature_jump": max(
            (
                d["max_curvature_jump"]
                for d in run_details
            ),
            default=0.0,
        ),

        "in_run_total_curvature_variation":
            math.fsum(
                d["total_curvature_variation"]
                for d in run_details
            ),

        "in_run_max_steering_jump_deg": max(
            (
                d["max_steering_jump_deg"]
                for d in run_details
            ),
            default=0.0,
        ),

        "in_run_total_steering_variation_deg":
            math.fsum(
                d["total_steering_variation_deg"]
                for d in run_details
            ),

        "in_run_steering_count": sum(
            d["steering_count"]
            for d in run_details
        ),

        "cusp_max_curvature_jump": max(
            (
                d["curvature_jump"]
                for d in cusp_details
            ),
            default=0.0,
        ),

        "cusp_total_curvature_variation":
            math.fsum(
                d["curvature_jump"]
                for d in cusp_details
            ),

        "cusp_max_steering_jump_deg": max(
            (
                d["steering_jump_deg"]
                for d in cusp_details
            ),
            default=0.0,
        ),

        "cusp_total_steering_variation_deg":
            math.fsum(
                d["steering_jump_deg"]
                for d in cusp_details
            ),

        "cusp_jumps_over_threshold": sum(
            d["steering_jump_deg"]
            >= (
                STEERING_COUNT_THRESHOLD_DEG
                - STEERING_COUNT_EPS
            )
            for d in cusp_details
        ),

        "runs": tuple(run_details),
        "cusps": tuple(cusp_details),
    })

    return result


def direction_aware_quality_improved(
    candidate,
    previous,
):
    """Conservative mixed-direction quality gate.

    This checks quality only, not geometric feasibility.
    """

    if (
        tuple(candidate["direction_sequence"])
        != tuple(previous["direction_sequence"])
    ):
        return False

    if (
        candidate["steering_count"]
        > previous["steering_count"]
    ):
        return False

    if not quality_improved(
        candidate,
        previous,
    ):
        return False

    return all(
        candidate[prefix + key]
        <= previous[prefix + key] + 1e-8
        for prefix in (
            "in_run_",
            "cusp_",
        )
        for key in QUALITY_KEYS
    )
