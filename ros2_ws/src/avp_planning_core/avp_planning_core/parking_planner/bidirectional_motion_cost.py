"""Autoware-inspired reverse and direction-change costs.

Preserve the existing S8 steering-aware edge cost.
All costs use positive absolute primitive length.
"""

from dataclasses import dataclass
import math

from ..models.enums import MovementDirection

from .motion_primitive import MotionPrimitive

from .steering_cost import (
    SteeringCostWeights,
    steering_aware_cost,
)


def _nonnegative(value, name):

    if (
        type(value) not in (float, int)
        or not math.isfinite(value)
        or value < 0.0
    ):
        raise ValueError(
            f"{name} must be finite and non-negative"
        )

    return float(value)


@dataclass(frozen=True, slots=True)
class BidirectionalCostWeights:

    reverse_weight: float = 0.7
    direction_change_weight: float = 2.0

    def __post_init__(self):

        _nonnegative(
            self.reverse_weight,
            "reverse_weight",
        )

        _nonnegative(
            self.direction_change_weight,
            "direction_change_weight",
        )


@dataclass(frozen=True, slots=True)
class BidirectionalCostResult:

    g_cost: float

    direction_distance_m: float

    direction_changed: bool

    reverse_penalty: float

    direction_change_penalty: float


def direction_change_cost(
    direction_distance_m,
    weight,
):

    distance = _nonnegative(
        direction_distance_m,
        "direction_distance_m",
    )

    weight = _nonnegative(
        weight,
        "direction_change_weight",
    )

    cost = weight * (
        1.0 + 1.0 / (1.0 + distance)
    )

    if not math.isfinite(cost):
        raise ValueError(
            "Non-finite direction-change cost"
        )

    return cost


def bidirectional_motion_cost(
    parent_g,
    primitive,
    previous_steering_rad,
    max_steering_rad,
    previous_direction,
    previous_direction_distance_m,
    steering_weights,
    bidirectional_weights,
):

    if type(primitive) is not MotionPrimitive:
        raise TypeError("Expected MotionPrimitive")

    if type(steering_weights) is not SteeringCostWeights:
        raise TypeError("Expected SteeringCostWeights")

    if type(bidirectional_weights) is not BidirectionalCostWeights:
        raise TypeError("Expected BidirectionalCostWeights")

    distance = _nonnegative(
        previous_direction_distance_m,
        "previous_direction_distance_m",
    )

    if previous_direction is None:

        if distance != 0.0:
            raise ValueError(
                "Root direction distance must be zero"
            )

    else:

        if (
            type(previous_direction) is not MovementDirection
            or previous_direction not in (
                MovementDirection.FORWARD,
                MovementDirection.REVERSE,
            )
        ):
            raise ValueError(
                "Invalid previous movement direction"
            )

        if distance <= 0.0:
            raise ValueError(
                "Previous direction distance must be positive"
            )

    # Preserve S8 arc-length and steering costs.
    base_g = steering_aware_cost(
        parent_g,
        primitive,
        previous_steering_rad,
        max_steering_rad,
        steering_weights,
    )

    reverse_penalty = 0.0

    if primitive.direction is MovementDirection.REVERSE:

        normalized_steering = (
            abs(primitive.steering_angle_rad)
            / max_steering_rad
        )

        weighted_length = primitive.length_m * (
            1.0
            + steering_weights.steering_weight
            * normalized_steering
        )

        reverse_penalty = (
            bidirectional_weights.reverse_weight
            * weighted_length
        )

    direction_changed = (
        previous_direction is not None
        and primitive.direction is not previous_direction
    )

    switch_penalty = 0.0

    if direction_changed:

        switch_penalty = direction_change_cost(
            distance,
            bidirectional_weights.direction_change_weight,
        )

    next_direction_distance = primitive.length_m + (
        0.0 if direction_changed else distance
    )

    total = (
        base_g
        + reverse_penalty
        + switch_penalty
    )

    for name, value in (
        ("g_cost", total),
        ("direction_distance_m", next_direction_distance),
        ("reverse_penalty", reverse_penalty),
        ("direction_change_penalty", switch_penalty),
    ):
        _nonnegative(value, name)

    return BidirectionalCostResult(
        g_cost=total,
        direction_distance_m=next_direction_distance,
        direction_changed=direction_changed,
        reverse_penalty=reverse_penalty,
        direction_change_penalty=switch_penalty,
    )
