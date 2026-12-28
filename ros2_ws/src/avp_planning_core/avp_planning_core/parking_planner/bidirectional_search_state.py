"""Direction-aware Hybrid A* search states.

Preserve the existing spatial-heading discretization.
Optionally distinguish forward and reverse arrivals.
"""

from dataclasses import dataclass
import math

from ..config.configuration import HybridAStarConfig

from ..models.geometry import Pose2D
from ..models.enums import MovementDirection

from .motion_primitive import MotionPrimitive
from .search_state import StateDiscretizer


BidirectionalStateKey = (
    tuple[int, int, int]
    | tuple[int, int, int, int]
)


@dataclass(frozen=True, slots=True)
class BidirectionalStateDiscretizer:

    config: HybridAStarConfig

    include_direction: bool = True

    def __post_init__(self):

        if type(self.config) is not HybridAStarConfig:
            raise TypeError(
                "Expected HybridAStarConfig"
            )

        if type(self.include_direction) is not bool:
            raise TypeError(
                "include_direction must be bool"
            )

    @property
    def heading_bins(self):

        return StateDiscretizer(
            self.config
        ).heading_bins

    def key(
        self,
        pose: Pose2D,
        direction: MovementDirection | None = None,
    ) -> BidirectionalStateKey:

        if direction is not None:

            if (
                type(direction) is not MovementDirection
                or direction not in (
                    MovementDirection.FORWARD,
                    MovementDirection.REVERSE,
                )
            ):
                raise ValueError(
                    "Invalid incoming movement direction"
                )

        spatial_key = StateDiscretizer(
            self.config
        ).key(pose)

        if not self.include_direction:

            return spatial_key

        direction_index = (
            0 if direction is None else int(direction)
        )

        return spatial_key + (direction_index,)


@dataclass(frozen=True, slots=True)
class BidirectionalSearchNode:
    """Immutable continuous search representative."""

    node_id: int

    pose: Pose2D

    key: BidirectionalStateKey

    g_cost: float

    h_cost: float

    parent_id: int | None

    incoming: MotionPrimitive | None

    direction_distance_m: float

    def __post_init__(self):

        if type(self.node_id) is not int or self.node_id < 0:
            raise ValueError("Invalid node ID")

        if type(self.pose) is not Pose2D:
            raise TypeError("Expected Pose2D")

        if (
            type(self.key) is not tuple
            or len(self.key) not in (3, 4)
            or any(
                type(value) is not int
                for value in self.key
            )
        ):
            raise ValueError("Invalid state key")

        for name in (
            "g_cost",
            "h_cost",
            "direction_distance_m",
        ):

            value = getattr(self, name)

            if (
                type(value) not in (int, float)
                or not math.isfinite(value)
                or value < 0.0
            ):
                raise ValueError(f"Invalid {name}")

        if not math.isfinite(
            self.g_cost + self.h_cost
        ):
            raise ValueError("Invalid total cost")

        if self.parent_id is None:

            if (
                self.incoming is not None
                or self.g_cost != 0.0
                or self.direction_distance_m != 0.0
            ):
                raise ValueError(
                    "Invalid root state"
                )

            direction_index = 0

        else:

            if (
                type(self.parent_id) is not int
                or not 0 <= self.parent_id < self.node_id
            ):
                raise ValueError(
                    "Invalid parent identity"
                )

            if type(self.incoming) is not MotionPrimitive:
                raise TypeError(
                    "Expected incoming MotionPrimitive"
                )

            if self.incoming.end_pose != self.pose:
                raise ValueError(
                    "Incoming endpoint mismatch"
                )

            if self.direction_distance_m < self.incoming.length_m:
                raise ValueError(
                    "Direction distance below primitive length"
                )

            direction_index = int(
                self.incoming.direction
            )

        if (
            len(self.key) == 4
            and self.key[3] != direction_index
        ):
            raise ValueError(
                "State key direction mismatch"
            )

    @property
    def direction(self):

        return (
            None
            if self.incoming is None
            else self.incoming.direction
        )

    @property
    def f_cost(self):

        return self.g_cost + self.h_cost
