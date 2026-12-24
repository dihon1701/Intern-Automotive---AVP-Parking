"""Forward Hybrid A* with optional PP07 RS tie-breaking and analytic shots.

The PP06 planner and its primitives, state model, cost and lower-bound
functions are reused without edits. The first fully certified feasible path
is returned; no continuous-space completeness or optimality claim.
"""
from dataclasses import dataclass
import heapq
import math
import time

from ..collision.continuous_collision_checker import ContinuousCollisionChecker
from ..config.configuration import HybridAStarConfig, PlanningConstraints
from ..models.enums import ModuleStatus, MotionPolicy, MovementDirection
from ..models.geometry import Pose2D
from ..models.path import PathPoint, PlanningPath
from ..planning.search_result import SearchResult
from ..planning.shared_planning_budget import SharedPlanningBudget
from .hybrid_astar_planner import arc_length_cost, ForwardHybridAStarPlanner
from .motion_primitive import ForwardMotionPrimitiveGenerator
from .search_state import SearchNode, StateDiscretizer
from .reeds_shepp_solver import ReedsSheppSolver
from .reeds_shepp_heuristic import ReedsSheppHeuristic
from .analytic_expansion import AnalyticExpansion

# Root (expansion 1), then 65, 129, ... . An expensive shot is not mandatory
# at each node. Policy/geometry/collision checks are never bypassed.
ANALYTIC_CADENCE = 64


def merge_forward_paths(prefix: PlanningPath, suffix: PlanningPath) -> PlanningPath:
    """Replace the intermediate stationary sentinel with the suffix's
    outgoing label, and offset suffix arc lengths. Exact pose seam required.
    Neither endpoint nor curvature is snapped. Caller certifies merged path.
    """
    if type(prefix) is not PlanningPath or type(suffix) is not PlanningPath:
        raise TypeError("Expected PlanningPath inputs")
    if not prefix.points or not suffix.points:
        raise ValueError("Cannot merge empty paths")
    if prefix.points[-1].pose != suffix.points[0].pose:
        raise ValueError("Nonidentical path seam")
    for path in (prefix, suffix):
        if any(p.direction is not MovementDirection.FORWARD for p in path.points[:-1]):
            raise ValueError("FORWARD_ONLY path required")
    offset=prefix.length_m
    points=prefix.points[:-1]+tuple(
        PathPoint(p.pose,p.direction,p.curvature,offset+p.accumulated_distance_m)
        for p in suffix.points)
    return PlanningPath(points)


class _DeadlineView:
    """One tighter local deadline, no independent iteration/cancellation state."""
    def __init__(self, shared, absolute_deadline):
        self.shared=shared
        self.deadline=absolute_deadline

    def remaining_time_sec(self):
        return max(0.,min(self.deadline-time.monotonic(),self.shared.remaining_time_sec()))

    def remaining_iterations(self):
        return self.shared.remaining_iterations()

    def is_cancelled(self):
        return self.shared.is_cancelled()

    def consume_iteration(self):
        return self.remaining_time_sec()>0. and self.shared.consume_iteration()


@dataclass(frozen=True,slots=True)
class AnalyticHybridSearchReport:
    result: SearchResult
    rs_evaluations: int
    rs_fallbacks: int
    analytic_attempts: int
    analytic_successes: int
    analytic_rejections: int
    analytic_interrupted: int
    solution_kind: str | None
    analytic_source: str | None
    analytic_word: str | None
    prefix_length_m: float | None
    shot_start: Pose2D | None


class AnalyticHybridAStarPlanner:
    """Request-bound, configurable RS tie-break and forward expansion.

    Use plan() for the established SearchResult contract, or plan_detailed()
    for additional diagnostic counters. Both respect the same shared budget.
    """
    def __init__(self, collision_checker: ContinuousCollisionChecker):
        if type(collision_checker) is not ContinuousCollisionChecker:
            raise TypeError("Expected ContinuousCollisionChecker")
        self._checker=collision_checker

    def plan(self,start_pose:Pose2D,goal_pose:Pose2D,constraints:PlanningConstraints,
             config:HybridAStarConfig,budget:SharedPlanningBudget)->SearchResult:
        return self.plan_detailed(start_pose,goal_pose,constraints,config,budget).result

    def plan_detailed(self,start_pose:Pose2D,goal_pose:Pose2D,constraints:PlanningConstraints,
                      config:HybridAStarConfig,budget:SharedPlanningBudget,
                      *,attempt_cap_sec:float|None=None,
                      analytic_only:bool=False,
                      heading_aware:bool=False)->AnalyticHybridSearchReport:
        started=time.monotonic()
        if type(start_pose) is not Pose2D or type(goal_pose) is not Pose2D:
            raise TypeError("Expected Pose2D inputs")
        if type(constraints) is not PlanningConstraints or type(config) is not HybridAStarConfig:
            raise TypeError("Expected validated constraints and config")
        if type(budget) is not SharedPlanningBudget:
            raise TypeError("Expected shared request budget")
        if attempt_cap_sec is not None and (
            type(attempt_cap_sec) not in (int,float) or not math.isfinite(attempt_cap_sec)
            or attempt_cap_sec<=0.):
            raise ValueError("Invalid attempt cap")
        cap=config.timeout_sec if attempt_cap_sec is None else min(config.timeout_sec,attempt_cap_sec)
        view=_DeadlineView(budget,started+cap)
        expanded=rs_evaluations=rs_fallbacks=0
        shots=shot_successes=shot_rejections=shot_interrupted=0

        def outcome(status,reason="",path=None,kind=None,source=None,word=None,
                    prefix_length=None,shot_start=None):
            return AnalyticHybridSearchReport(
                SearchResult(status,path,expanded,max(0.,time.monotonic()-started),reason),
                rs_evaluations,rs_fallbacks,shots,shot_successes,shot_rejections,
                shot_interrupted,kind,source,word,prefix_length,shot_start)

        def interrupted(include_iterations=True):
            if view.is_cancelled():
                return outcome(ModuleStatus.CANCELLED,"Request cancelled")
            if view.remaining_time_sec()<=0.:
                return outcome(ModuleStatus.TIMED_OUT,"Shared/local deadline reached")
            if include_iterations and (budget.remaining_iterations()<=0 or expanded>=config.max_iterations):
                return outcome(ModuleStatus.TIMED_OUT,"Iteration budget exhausted")
            return None

        original=self._checker.geometry.request.configuration
        if constraints!=original.constraints or config!=original.hybrid_astar:
            return outcome(ModuleStatus.FAILURE,"Configuration differs from bound request")
        if constraints.motion_policy is not MotionPolicy.FORWARD_ONLY:
            return outcome(ModuleStatus.FAILURE,"Only FORWARD_ONLY is approved")
        disc=StateDiscretizer(config)
        gen=ForwardMotionPrimitiveGenerator(self._checker.kinematics,config,constraints)
        heuristic = ReedsSheppHeuristic(
            ReedsSheppSolver(self._checker.kinematics),
            constraints.goal_position_tolerance_m,
            config.use_reeds_shepp_heuristic,
            goal_yaw_tolerance_rad=(
                constraints.goal_yaw_tolerance_rad
                if heading_aware
                else None
            ),
        )
        analytic=AnalyticExpansion(self._checker)

        def goal_met(pose):
            return (math.hypot(pose.x-goal_pose.x,pose.y-goal_pose.y)<=constraints.goal_position_tolerance_m
                    and abs(math.remainder(pose.yaw-goal_pose.yaw,math.tau))<=constraints.goal_yaw_tolerance_rad)

        def estimate(pose):
            nonlocal rs_evaluations,rs_fallbacks
            # RS-R03 requires the actual SharedPlanningBudget, not a view.
            # Check tight local deadline on both sides of the call below.
            if interrupted(False) is not None:
                return None
            if config.use_reeds_shepp_heuristic:
                rs_evaluations+=1
            h=heuristic.estimate(pose,goal_pose,budget)
            if h is not None and config.use_reeds_shepp_heuristic and h.rs_exact_m is None:
                rs_fallbacks+=1
            return None if interrupted(False) is not None else h

        def certified(path):
            if not path.points or path.points[0].pose!=start_pose or not goal_met(path.points[-1].pose):
                return False
            if any(p.direction is not MovementDirection.FORWARD for p in path.points[:-1]):
                return False
            return self._checker.check_path(path).is_valid

        stop=interrupted()
        if stop is not None:return stop
        valid_start=self._checker.check_pose(start_pose).is_valid
        stop=interrupted(False)
        if stop is not None:return stop
        if not valid_start:return outcome(ModuleStatus.FAILURE,"Invalid start footprint")
        valid_goal=self._checker.check_pose(goal_pose).is_valid
        stop=interrupted(False)
        if stop is not None:return stop
        if not valid_goal:return outcome(ModuleStatus.FAILURE,"Invalid goal footprint")
        h=estimate(start_pose)
        if h is None:return interrupted(False) or outcome(ModuleStatus.TIMED_OUT,"Heuristic interrupted")
        root=SearchNode(0,start_pose,disc.key(start_pose),0.,h.euclidean_m,None,None)
        nodes={0:root}
        best={root.key:(0.,0)}
        heap=[h.priority(0.,0)]
        next_id=1
        if goal_met(start_pose):
            path=ForwardHybridAStarPlanner._reconstruct(nodes,root)
            ok=certified(path)
            stop=interrupted(False)
            if stop is not None:return stop
            if ok:return outcome(ModuleStatus.SUCCESS,path=path,kind="ROOT_GOAL")

        while heap:
            stop=interrupted()
            if stop is not None:return stop
            _,_,_,node_id=heapq.heappop(heap)
            node=nodes[node_id]
            if best.get(node.key)!=(node.g_cost,node_id):
                continue
            if not view.consume_iteration():
                return interrupted() or outcome(ModuleStatus.TIMED_OUT,"Iteration denied")
            expanded+=1
            if config.use_reeds_shepp_expansion and (expanded-1)%ANALYTIC_CADENCE==0:
                shots+=1
                shot=analytic.expand(node.pose,goal_pose,view)
                if shot.status in (ModuleStatus.CANCELLED,ModuleStatus.TIMED_OUT):
                    shot_interrupted+=1
                    return interrupted(False) or outcome(shot.status,shot.reason)
                if shot.status is ModuleStatus.SUCCESS:
                    shot_successes+=1
                    prefix=ForwardHybridAStarPlanner._reconstruct(nodes,node)
                    try:
                        combined=merge_forward_paths(prefix,shot.path)
                    except (TypeError,ValueError):
                        combined=None
                    stop=interrupted(False)
                    if stop is not None:return stop
                    ok=combined is not None and certified(combined)
                    stop=interrupted(False)
                    if stop is not None:return stop
                    if ok:
                        return outcome(ModuleStatus.SUCCESS,path=combined,kind="ANALYTIC",
                                       source=shot.source,word=shot.word,
                                       prefix_length=prefix.length_m,shot_start=node.pose)
                    shot_rejections+=1
                else:
                    shot_rejections+=1
                stop=interrupted(False)
                if stop is not None:return stop

            if analytic_only:
                return outcome(
                    ModuleStatus.FAILURE,
                    "No certified direct analytic connection"
                )

            for primitive in gen.generate(node.pose):
                stop=interrupted(False)
                if stop is not None:return stop
                pose=primitive.end_pose
                key=disc.key(pose)
                g=arc_length_cost(node.g_cost,primitive)
                is_goal=goal_met(pose)
                old=best.get(key)
                if not is_goal and old is not None and g>=old[0]:
                    continue
                valid=self._checker.check_motion(primitive.start_pose,
                        primitive.signed_distance_m,primitive.steering_angle_rad).is_valid
                stop=interrupted(False)
                if stop is not None:return stop
                if not valid:continue
                # Goal children precede cell pruning (same as PP06).
                if is_goal:
                    child=SearchNode(next_id,pose,key,g,0.,node_id,primitive)
                    next_id+=1
                    path=ForwardHybridAStarPlanner._reconstruct(nodes,child)
                    ok=certified(path)
                    stop=interrupted(False)
                    if stop is not None:return stop
                    if ok:return outcome(ModuleStatus.SUCCESS,path=path,kind="LATTICE_GOAL")
                    continue
                h=estimate(pose)
                if h is None:return interrupted(False) or outcome(ModuleStatus.TIMED_OUT,"Heuristic interrupted")
                child=SearchNode(next_id,pose,key,g,h.euclidean_m,node_id,primitive)
                next_id+=1
                nodes[child.node_id]=child
                best[key]=(g,child.node_id)
                # Exact-goal RS distance only resolves equal primary f.
                heapq.heappush(heap,h.priority(g,child.node_id))
        return interrupted() or outcome(ModuleStatus.FAILURE,"Open set exhausted; no certified forward path")
