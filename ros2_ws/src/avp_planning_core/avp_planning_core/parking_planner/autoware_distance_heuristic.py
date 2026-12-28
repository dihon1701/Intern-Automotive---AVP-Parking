"""Autoware-style weighted Dijkstra and Reeds-Shepp heuristic.

This is a weighted search priority, not an admissible
lower-bound or collision feasibility certificate.
"""

from dataclasses import dataclass
import math

from .autoware_distance_map import (
    CollisionFreeDistanceMap,
)

from .reeds_shepp_heuristic import (
    ReedsSheppHeuristic,
)


@dataclass(frozen=True, slots=True)
class AutowareDistanceEstimate:

    euclidean_m: float
    rs_exact_m: float | None
    dijkstra_m: float
    cost_m: float
    source: str

    def priority(self, g_m, node_id):

        if not math.isfinite(g_m) or g_m < 0.0:
            raise ValueError("Invalid accumulated cost")

        f = g_m + self.cost_m

        if not math.isfinite(f):
            raise ValueError("Invalid weighted priority")

        # Primary priority follows Autoware's f = g + h.
        # Node ID resolves equal priorities deterministically.
        return (f, 0.0, 0.0, node_id)


@dataclass(frozen=True, slots=True)
class AutowareDistanceHeuristic:

    base_heuristic: ReedsSheppHeuristic

    distance_map: CollisionFreeDistanceMap

    weight: float = 2.0

    def __post_init__(self):

        if (
            type(self.weight) not in (int, float)
            or not math.isfinite(self.weight)
            or self.weight <= 0.0
        ):
            raise ValueError("Invalid heuristic weight")

    def estimate(
        self,
        pose,
        goal_pose,
        budget=None,
    ):

        base = self.base_heuristic.estimate(
            pose,
            goal_pose,
            budget,
        )

        if base is None:
            return None

        dijkstra = self.distance_map.distance_at(pose)

        euclidean = math.hypot(
            pose.x - goal_pose.x,
            pose.y - goal_pose.y,
        )

        if math.isfinite(dijkstra):

            distance = dijkstra

            source = "AUTOWARE_DIJKSTRA"

        else:

            # The raster map is approximate.
            # Unreachable grid cells must not be treated
            # as proof of continuous-path infeasibility.
            distance = euclidean

            source = "AUTOWARE_GRID_FALLBACK"

        if base.rs_exact_m is not None:

            distance = max(
                distance,
                base.rs_exact_m,
            )

            source += "_RS"

        weighted = self.weight * distance

        if not math.isfinite(weighted):
            raise ValueError("Nonfinite weighted heuristic")

        return AutowareDistanceEstimate(
            euclidean_m=base.euclidean_m,
            rs_exact_m=base.rs_exact_m,
            dijkstra_m=dijkstra,
            cost_m=weighted,
            source=source,
        )
