"""Hybrid A* cost/heuristic foundations; search engine added in HA-R04."""
import math

from ..models.geometry import Pose2D
from .motion_primitive import MotionPrimitive


def euclidean_heuristic(pose: Pose2D, goal_pose: Pose2D,
                         goal_position_tolerance_m: float = 0.0) -> float:
    """Lower bound on remaining arc length to the accepted position region.

    With zero tolerance this is the ordinary Euclidean heuristic. Subtracting
    the allowed position tolerance avoids overestimating distance to a goal
    accepted before the exact center. Yaw constraints only increase the
    required distance; ignoring them here is conservative.
    """
    if type(pose) is not Pose2D or type(goal_pose) is not Pose2D:
        raise TypeError("pose and goal_pose must be Pose2D")
    if (type(goal_position_tolerance_m) not in (int, float)
            or not math.isfinite(goal_position_tolerance_m)
            or goal_position_tolerance_m < 0):
        raise ValueError("Goal position tolerance must be finite and non-negative")
    distance = math.hypot(goal_pose.x - pose.x, goal_pose.y - pose.y)
    if not math.isfinite(distance):
        raise ValueError("Euclidean distance must be finite")
    return max(0.0, distance - goal_position_tolerance_m)


def arc_length_cost(parent_g: float, primitive: MotionPrimitive) -> float:
    """Accumulate absolute rear-axle arc length, with no unapproved penalties."""
    if type(primitive) is not MotionPrimitive:
        raise TypeError("primitive must be MotionPrimitive")
    if type(parent_g) not in (int, float) or not math.isfinite(parent_g) or parent_g < 0:
        raise ValueError("Parent cost must be finite and non-negative")
    total = parent_g + primitive.length_m
    if not math.isfinite(total):
        raise ValueError("Accumulated cost must be finite")
    return float(total)

# HA-R04 concrete search engine; HA-R03 cost functions above are preserved.
from dataclasses import replace
import heapq
import time

from ..collision.continuous_collision_checker import ContinuousCollisionChecker
from ..config.configuration import HybridAStarConfig, PlanningConstraints
from ..models.enums import ModuleStatus, MotionPolicy, MovementDirection
from ..models.path import PathPoint, PlanningPath
from ..planning.budget import PlanningBudget
from ..planning.search_result import SearchResult
from .motion_primitive import ForwardMotionPrimitiveGenerator
from .search_state import SearchNode, StateDiscretizer


class ForwardHybridAStarPlanner:
    """Concrete HybridAStarPlanner for the static forward-only PP06 PoC.

    A cell stores its best g representative; immutable nodes retain exact parent
    identities. Lower g can reopen a cell. Goal children are checked before cell
    pruning. This is a resolution-limited feasible-path search, not an optimal
    or complete continuous-space planner.
    """

    def __init__(self, collision_checker: ContinuousCollisionChecker):
        if type(collision_checker) is not ContinuousCollisionChecker:
            raise TypeError("Expected request-bound ContinuousCollisionChecker")
        self._checker = collision_checker

    @staticmethod
    def _reconstruct(nodes, end):
        chain = []
        node = end
        while node.parent_id is not None:
            chain.append(node.incoming)
            node = nodes[node.parent_id]
        points = []
        distance = 0.0
        pose = node.pose
        for primitive in reversed(chain):
            if primitive.start_pose != pose:
                raise RuntimeError("Parent chain discontinuity")
            points.append(PathPoint(pose, primitive.direction, primitive.curvature, distance))
            distance += primitive.length_m
            pose = primitive.end_pose
        if pose != end.pose:
            raise RuntimeError("Reconstruction endpoint mismatch")
        points.append(PathPoint(pose, MovementDirection.STATIONARY, 0.0, distance))
        return PlanningPath(tuple(points))

    def plan(self, start_pose: Pose2D, goal_pose: Pose2D,
             constraints: PlanningConstraints, config: HybridAStarConfig,
             budget: PlanningBudget) -> SearchResult:
        started = time.monotonic()
        expanded = 0

        def outcome(status, reason="", path=None):
            return SearchResult(status, path, expanded, max(0.0,time.monotonic()-started), reason)

        def interrupted(include_iterations=True):
            if budget.is_cancelled():
                return outcome(ModuleStatus.CANCELLED,"Request cancelled")
            if budget.remaining_time_sec() <= 0 or time.monotonic()-started >= config.timeout_sec:
                return outcome(ModuleStatus.TIMED_OUT,"Shared/local time limit reached")
            if include_iterations and (budget.remaining_iterations() <= 0 or expanded >= config.max_iterations
                                       or budget.is_exhausted()):
                return outcome(ModuleStatus.TIMED_OUT,"Iteration budget exhausted")
            return None

        if type(start_pose) is not Pose2D or type(goal_pose) is not Pose2D:
            raise TypeError("Start and goal must be Pose2D")
        if type(constraints) is not PlanningConstraints or type(config) is not HybridAStarConfig:
            raise TypeError("Expected validated constraints and config")
        if config.use_reeds_shepp_heuristic or config.use_reeds_shepp_expansion:
            return outcome(ModuleStatus.FAILURE,"Reeds-Shepp is deferred to PP07; flags must be false")
        original = self._checker.geometry.request.configuration
        if constraints != original.constraints or config != replace(
                original.hybrid_astar,use_reeds_shepp_heuristic=False,use_reeds_shepp_expansion=False):
            return outcome(ModuleStatus.FAILURE,"Search configuration differs from bound request")
        if constraints.motion_policy is not MotionPolicy.FORWARD_ONLY:
            return outcome(ModuleStatus.FAILURE,"PP06 supports FORWARD_ONLY")
        disc = StateDiscretizer(config)
        gen = ForwardMotionPrimitiveGenerator(self._checker.kinematics,config,constraints)
        tolerance = constraints.goal_position_tolerance_m

        def goal_met(pose):
            return (math.hypot(pose.x-goal_pose.x,pose.y-goal_pose.y) <= tolerance and
                    abs(math.remainder(pose.yaw-goal_pose.yaw,math.tau)) <= constraints.goal_yaw_tolerance_rad)

        def heuristic(pose):
            return euclidean_heuristic(pose,goal_pose,tolerance)

        stop = interrupted()
        if stop is not None: return stop
        if not self._checker.check_pose(start_pose).is_valid:
            return outcome(ModuleStatus.FAILURE,"Invalid start footprint")
        if not self._checker.check_pose(goal_pose).is_valid:
            return outcome(ModuleStatus.FAILURE,"Invalid goal footprint")
        stop = interrupted()
        if stop is not None: return stop
        root = SearchNode(0,start_pose,disc.key(start_pose),0.0,heuristic(start_pose),None,None)
        nodes = {0:root}
        best = {root.key:(0.0,0)}
        queue = [(root.f_cost,root.h_cost,0)]
        if goal_met(start_pose):
            path = self._reconstruct(nodes,root)
            stop=interrupted(False)
            if stop is not None: return stop
            return outcome(ModuleStatus.SUCCESS,path=path)
        next_id=1

        while queue:
            stop=interrupted()
            if stop is not None: return stop
            _,_,identifier=heapq.heappop(queue)
            node=nodes[identifier]
            if best.get(node.key)!=(node.g_cost,identifier):
                continue  # Stale heap entry from an improved representative.
            if not budget.consume_iteration():
                return interrupted() or outcome(ModuleStatus.TIMED_OUT,"Iteration denied")
            expanded+=1
            for primitive in gen.generate(node.pose):
                # A granted last expansion may evaluate its children. Time
                # and cancellation still apply during the expansion.
                stop=interrupted(False)
                if stop is not None: return stop
                pose=primitive.end_pose
                key=disc.key(pose)
                g=arc_length_cost(node.g_cost,primitive)
                is_goal=goal_met(pose)
                old=best.get(key)
                if not is_goal and old is not None and g >= old[0]:
                    continue
                certified=self._checker.check_motion(primitive.start_pose,
                    primitive.signed_distance_m,primitive.steering_angle_rad)
                stop=interrupted(False)
                if stop is not None: return stop
                if not certified.is_valid:
                    continue
                child=SearchNode(next_id,pose,key,g,heuristic(pose),node.node_id,primitive)
                next_id+=1
                if is_goal:
                    path=self._reconstruct(nodes,child)
                    valid=self._checker.check_path(path).is_valid
                    stop=interrupted(False)
                    if stop is not None: return stop
                    if valid:
                        return outcome(ModuleStatus.SUCCESS,path=path)
                    # An uncertifiable whole chain may never be returned.
                    continue
                nodes[child.node_id]=child
                best[key]=(g,child.node_id)
                heapq.heappush(queue,(child.f_cost,child.h_cost,child.node_id))
        return interrupted() or outcome(ModuleStatus.FAILURE,"Open set exhausted; no certified goal path")
