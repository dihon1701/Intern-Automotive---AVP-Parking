"""Dynamic curvature and steering quality metrics."""

import math


QUALITY_KEYS = (
    "max_curvature_jump",
    "total_curvature_variation",
    "max_steering_jump_deg",
    "total_steering_variation_deg",
)


def curvature_metrics(curvatures, wheelbase):

    k = list(curvatures)

    steering = [
        math.degrees(math.atan(wheelbase * value))
        for value in k
    ]

    dk = [
        abs(b-a)
        for a, b in zip(k[:-1], k[1:])
    ]

    dd = [
        abs(b-a)
        for a, b in zip(steering[:-1], steering[1:])
    ]

    return {
        "max_abs_curvature": max(map(abs, k), default=0.0),
        "max_curvature_jump": max(dk, default=0.0),
        "total_curvature_variation": sum(dk),
        "max_steering_jump_deg": max(dd, default=0.0),
        "total_steering_variation_deg": sum(dd),
    }


def path_metrics(path, wheelbase):

    result = curvature_metrics(
        [p.curvature for p in path.points[:-1]],
        wheelbase,
    )

    result["point_count"] = len(path.points)
    result["length_m"] = path.length_m

    return result


def quality_improved(candidate, previous):

    return (
        candidate["total_steering_variation_deg"]
        < previous["total_steering_variation_deg"] - 1e-4
        and all(
            candidate[key] <= previous[key] + 1e-8
            for key in QUALITY_KEYS
        )
    )


def quality_targets_met(candidate, baseline):

    return all(
        candidate[key] <= 0.5 * baseline[key] + 1e-8
        for key in QUALITY_KEYS
    )
