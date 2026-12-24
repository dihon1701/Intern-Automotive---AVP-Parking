"""Position and optional heading-region lower bounds.

Exact-goal RS distance remains a tie-break and is not
a feasibility gate or a tolerance-region lower bound.
"""
from dataclasses import dataclass
import math

from ..models.geometry import Pose2D
from ..planning.shared_planning_budget import SharedPlanningBudget
from .reeds_shepp_solver import ReedsSheppSolver


@dataclass(frozen=True, slots=True)
class HeuristicEstimate:
    euclidean_m: float
    rs_exact_m: float | None
    tie_break_m: float
    source: str
    heading_bound_m: float = 0.0

    @property
    def lower_bound_m(self):
        return max(
            self.euclidean_m,
            self.heading_bound_m,
        )

    def priority(self, g_m: float, node_id: int):
        """Combined lower bound with exact RS tie-break."""
        if type(g_m) not in (int, float) or not math.isfinite(g_m) or g_m < 0:
            raise ValueError("Invalid accumulated arc length")
        if type(node_id) is not int or node_id < 0:
            raise ValueError("Invalid deterministic node ID")
        f = g_m + self.lower_bound_m
        if not math.isfinite(f):
            raise ValueError("Nonfinite search priority")
        return (f, self.tie_break_m, self.euclidean_m, node_id)


@dataclass(frozen=True, slots=True)
class ReedsSheppHeuristic:
    solver: ReedsSheppSolver
    goal_position_tolerance_m: float
    enabled: bool = True
    goal_yaw_tolerance_rad: float | None = None

    def __post_init__(self):
        if type(self.solver) is not ReedsSheppSolver:
            raise TypeError("Expected ReedsSheppSolver")
        if type(self.enabled) is not bool:
            raise TypeError("enabled must be bool")

        tolerance = self.goal_yaw_tolerance_rad

        if tolerance is not None:
            if (
                type(tolerance) not in (int, float)
                or not math.isfinite(tolerance)
                or not 0.0 <= tolerance <= math.pi
            ):
                raise ValueError(
                    "Invalid goal yaw tolerance"
                )
        from .hybrid_astar_planner import euclidean_heuristic
        p = Pose2D(0., 0., 0.)
        euclidean_heuristic(p, p, self.goal_position_tolerance_m)

    def estimate(self, pose: Pose2D, goal_pose: Pose2D,
                 budget: SharedPlanningBudget | None = None) -> HeuristicEstimate | None:
        """None signals interruption, not geometric infeasibility.

        No search expansion is consumed. A granted final expansion may
        evaluate children even when no additional iteration can be granted.
        The caller owns the local deadline and search iteration checks.
        """
        if budget is not None and type(budget) is not SharedPlanningBudget:
            raise TypeError("Expected SharedPlanningBudget")

        def interrupted():
            return budget is not None and (
                budget.is_cancelled() or budget.remaining_time_sec() <= 0.)

        # Deferred import allows the future Hybrid A* integration to import
        # this module without a circular module initialization.
        from .hybrid_astar_planner import euclidean_heuristic
        h = euclidean_heuristic(
            pose,
            goal_pose,
            self.goal_position_tolerance_m,
        )

        heading_bound = 0.0

        if self.goal_yaw_tolerance_rad is not None:

            yaw_error = abs(
                math.remainder(
                    goal_pose.yaw - pose.yaw,
                    math.tau,
                )
            )

            required_yaw_change = max(
                0.0,
                yaw_error - self.goal_yaw_tolerance_rad,
            )

            heading_bound = (
                self.solver.radius_m
                * required_yaw_change
            )
        if interrupted():
            return None
        if not self.enabled:
            return HeuristicEstimate(
                h, None, h,
                "EUCLIDEAN_DISABLED",
                heading_bound,
            )
        candidate = self.solver.shortest(pose, goal_pose)
        if interrupted():
            return None
        if candidate is None:
            return HeuristicEstimate(
                h, None, h,
                "EUCLIDEAN_NO_RS_CANDIDATE",
                heading_bound,
            )
        rs = candidate.length_m
        if not math.isfinite(rs) or rs < 0:
            raise ValueError("Invalid RS length")
        return HeuristicEstimate(
            h, rs, rs,
            "REEDS_SHEPP_TIE_BREAK",
            heading_bound,
        )
