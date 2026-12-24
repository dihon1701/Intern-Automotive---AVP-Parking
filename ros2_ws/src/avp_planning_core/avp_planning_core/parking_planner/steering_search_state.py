"""Steering-aware search state for experimental Hybrid A*."""

from dataclasses import dataclass
import math

from .search_state import SearchNode, StateDiscretizer


SteeringStateKey = tuple[int, int, int, int]


class SteeringStateDiscretizer:
    def __init__(self, config, steering_angles):
        self.spatial = StateDiscretizer(config)
        self.steering_angles = tuple(steering_angles)

        if not self.steering_angles:
            raise ValueError("Empty steering samples")

        if any(
            not math.isfinite(a)
            for a in self.steering_angles
        ):
            raise ValueError("Non-finite steering sample")

        if len(set(self.steering_angles)) != len(
            self.steering_angles
        ):
            raise ValueError("Duplicate steering samples")

        self.indices = {
            angle: index
            for index, angle in enumerate(
                self.steering_angles
            )
        }

    def key(self, pose, steering_rad):
        if steering_rad not in self.indices:
            raise ValueError(
                "Steering is not a configured sample"
            )

        return (
            *self.spatial.key(pose),
            self.indices[steering_rad],
        )


@dataclass(frozen=True, slots=True)
class SteeringSearchNode(SearchNode):
    key: SteeringStateKey

    def __post_init__(self):
        if (
            type(self.key) is not tuple
            or len(self.key) != 4
            or any(type(i) is not int for i in self.key)
            or self.key[3] < 0
        ):
            raise ValueError("Expected four-dimensional key")

        # Reuse the existing node validation contract.
        SearchNode(
            self.node_id,
            self.pose,
            self.key[:3],
            self.g_cost,
            self.h_cost,
            self.parent_id,
            self.incoming,
        )
