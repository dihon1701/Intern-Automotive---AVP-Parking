"""Continuous Hybrid A* state and deterministic spatial/heading cell keys."""
from dataclasses import dataclass
import math

from ..config.configuration import HybridAStarConfig
from ..models.geometry import Pose2D
from .motion_primitive import MotionPrimitive

StateKey = tuple[int, int, int]


@dataclass(frozen=True, slots=True)
class StateDiscretizer:
    config: HybridAStarConfig

    def __post_init__(self):
        if type(self.config) is not HybridAStarConfig:
            raise TypeError("config must be HybridAStarConfig")

    @property
    def heading_bins(self) -> int:
        # Equal periodic bins, no seam gap if resolution does not divide 2*pi.
        return math.ceil(math.tau / self.config.yaw_resolution_rad)

    def key(self, pose: Pose2D) -> StateKey:
        """Nearest-cell indices; ties toward increasing index. Wrap heading at seam."""
        if type(pose) is not Pose2D:
            raise TypeError("pose must be Pose2D")
        r = self.config.xy_resolution_m
        n = self.heading_bins
        width = math.tau / n
        return (math.floor(pose.x/r + 0.5),
                math.floor(pose.y/r + 0.5),
                math.floor((pose.yaw % math.tau)/width + 0.5) % n)


@dataclass(frozen=True, slots=True)
class SearchNode:
    """Immutable continuous representative; parent identity is not a cell key."""
    node_id: int
    pose: Pose2D
    key: StateKey
    g_cost: float
    h_cost: float
    parent_id: int | None
    incoming: MotionPrimitive | None

    def __post_init__(self):
        if type(self.node_id) is not int or self.node_id < 0:
            raise ValueError("Invalid node_id")
        if type(self.pose) is not Pose2D:
            raise TypeError("pose must be Pose2D")
        if type(self.key) is not tuple or len(self.key) != 3 or any(type(i) is not int for i in self.key):
            raise ValueError("key must be three integers")
        for name in ("g_cost", "h_cost"):
            x = getattr(self, name)
            if type(x) not in (float, int) or not math.isfinite(x) or x < 0:
                raise ValueError(f"Invalid {name}")
        if not math.isfinite(self.g_cost + self.h_cost):
            raise ValueError("Invalid total node cost")
        if self.parent_id is None:
            if self.incoming is not None or self.g_cost != 0:
                raise ValueError("Root must have zero cost and no incoming primitive")
        else:
            if type(self.parent_id) is not int or not 0 <= self.parent_id < self.node_id:
                raise ValueError("Invalid parent identity")
            if type(self.incoming) is not MotionPrimitive or self.incoming.end_pose != self.pose:
                raise ValueError("Child must retain exact incoming primitive endpoint")

    @property
    def f_cost(self):
        return self.g_cost + self.h_cost
