"""Dynamic curvature and steering quality metrics."""

import math


QUALITY_KEYS = (
    "max_curvature_jump",
    "total_curvature_variation",
    "max_steering_jump_deg",
    "total_steering_variation_deg",
)


STEERING_COUNT_THRESHOLD_DEG = 2.0
STEERING_COUNT_EPS = 1e-9


def steering_adjustment_count(
    steering_angles_deg,
    threshold_deg=STEERING_COUNT_THRESHOLD_DEG,
):
    """Count significant directional steering adjustments.

    Consecutive steering changes with the same direction
    belong to one adjustment.

    Reversal must reach threshold_deg before starting
    another adjustment.

    This is a planned-path quality metric, not a physical
    steering actuator measurement.
    """

    values = list(steering_angles_deg)

    if (
        not math.isfinite(threshold_deg)
        or threshold_deg <= 0.0
    ):
        raise ValueError("Invalid steering count threshold")

    if not all(map(math.isfinite, values)):
        raise ValueError("Invalid steering angles")

    if len(values) < 2:
        return 0

    count = 0
    anchor = 0
    extreme = 0
    trend = 0

    eps = STEERING_COUNT_EPS

    for i in range(1, len(values)):

        current = values[i]

        if trend == 0:

            change = current - values[anchor]

            if change >= threshold_deg - eps:

                trend = 1
                extreme = i

            elif change <= -threshold_deg + eps:

                trend = -1
                extreme = i

        elif trend > 0:

            if current > values[extreme]:

                extreme = i

            elif (
                values[extreme] - current
                >= threshold_deg - eps
            ):

                count += 1
                anchor = extreme
                extreme = i
                trend = -1

        else:

            if current < values[extreme]:

                extreme = i

            elif (
                current - values[extreme]
                >= threshold_deg - eps
            ):

                count += 1
                anchor = extreme
                extreme = i
                trend = 1

    if trend != 0:

        count += 1

    return count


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

    steering_angles_deg = [
        math.degrees(
            math.atan(wheelbase * point.curvature)
        )
        for point in path.points[:-1]
    ]

    result["steering_count"] = (
        steering_adjustment_count(
            steering_angles_deg
        )
    )

    result["steering_count_threshold_deg"] = (
        STEERING_COUNT_THRESHOLD_DEG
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
