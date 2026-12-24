"""Experimental steering-aware Hybrid A* edge cost."""

from dataclasses import dataclass
import math

from .hybrid_astar_planner import arc_length_cost


@dataclass(frozen=True, slots=True)
class SteeringCostWeights:
    steering_weight: float = 0.2
    steering_change_weight_m: float = 0.5

    def __post_init__(self):
        for value in (
            self.steering_weight,
            self.steering_change_weight_m,
        ):
            if (
                type(value) not in (float, int)
                or not math.isfinite(value)
                or value < 0
            ):
                raise ValueError(
                    "Weights must be finite and non-negative"
                )


def steering_aware_cost(
    parent_g,
    primitive,
    previous_steering_rad,
    max_steering_rad,
    weights,
):
    if type(weights) is not SteeringCostWeights:
        raise TypeError("Expected SteeringCostWeights")

    if (
        not math.isfinite(max_steering_rad)
        or max_steering_rad <= 0
    ):
        raise ValueError("Invalid maximum steering")

    delta = primitive.steering_angle_rad
    previous = previous_steering_rad

    for angle in (delta, previous):
        if (
            not math.isfinite(angle)
            or abs(angle) > max_steering_rad + 1e-12
        ):
            raise ValueError("Steering exceeds vehicle limit")

    base_cost = arc_length_cost(parent_g, primitive)

    steering_cost = (
        weights.steering_weight
        * primitive.length_m
        * abs(delta)
        / max_steering_rad
    )

    steering_change_cost = (
        weights.steering_change_weight_m
        * abs(delta - previous)
        / max_steering_rad
    )

    total = (
        base_cost
        + steering_cost
        + steering_change_cost
    )

    if not math.isfinite(total):
        raise ValueError("Non-finite accumulated cost")

    return total
