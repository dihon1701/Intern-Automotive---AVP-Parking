"""Experimental steering-aware analytic Hybrid A*.

Original collision checking, motion primitives, heuristic,
analytic expansion and shared budget are preserved.
"""

import heapq
import math
import time

from ..collision.continuous_collision_checker import ContinuousCollisionChecker
from ..config.configuration import HybridAStarConfig, PlanningConstraints
from ..models.enums import ModuleStatus, MotionPolicy, MovementDirection
from ..models.geometry import Pose2D
from ..planning.search_result import SearchResult
from ..planning.shared_planning_budget import SharedPlanningBudget

from .hybrid_astar_planner import ForwardHybridAStarPlanner
from .motion_primitive import ForwardMotionPrimitiveGenerator
from .reeds_shepp_solver import ReedsSheppSolver
from .reeds_shepp_heuristic import ReedsSheppHeuristic
from .analytic_expansion import AnalyticExpansion

from .autoware_expansion_distance import (
    adaptive_expansion_distance,
)

from .autoware_motion_cost import (
    goal_lateral_distance_cost,
    obstacle_distance_cost,
)

from .autoware_distance_map import (
    build_collision_free_distance_map,
)

from .autoware_distance_heuristic import (
    AutowareDistanceHeuristic,
)

from .analytic_hybrid_astar_planner import (
    ANALYTIC_CADENCE,
    _DeadlineView,
    AnalyticHybridSearchReport,
    merge_forward_paths,
)

from .steering_cost import (
    SteeringCostWeights,
    steering_aware_cost,
)

from .search_state import (
    SearchNode,
    StateDiscretizer,
)


class SteeringAwareHybridAStarPlanner:
    """Experimental steering-aware Hybrid A* with forward analytic expansion.

    Use plan() for the established SearchResult contract, or plan_detailed()
    for additional diagnostic counters. Both respect the same shared budget.
    """
    def __init__(
        self,
        collision_checker: ContinuousCollisionChecker,
        *,
        weights=SteeringCostWeights(0.5, 0.25),
        initial_steering_rad=0.0,
        distance_heuristic_weight=None,
        goal_lat_distance_weight=0.0,
        obstacle_distance_weight=0.0,
        adaptive_expansion=False,
        search_policy="AVP_ANALYTIC",
    ):
        if type(collision_checker) is not ContinuousCollisionChecker:
            raise TypeError("Expected ContinuousCollisionChecker")

        if type(weights) is not SteeringCostWeights:
            raise TypeError("Expected SteeringCostWeights")

        if not math.isfinite(initial_steering_rad):
            raise ValueError("Invalid initial steering")

        if distance_heuristic_weight is not None:
            if (
                type(distance_heuristic_weight)
                not in (int, float)
                or not math.isfinite(distance_heuristic_weight)
                or distance_heuristic_weight <= 0.0
            ):
                raise ValueError("Invalid distance heuristic weight")

        self._distance_heuristic_weight = distance_heuristic_weight

        if (
            type(goal_lat_distance_weight) not in (int, float)
            or not math.isfinite(goal_lat_distance_weight)
            or goal_lat_distance_weight < 0.0
        ):
            raise ValueError("Invalid goal lateral distance weight")

        self._goal_lat_distance_weight = goal_lat_distance_weight

        if (
            type(obstacle_distance_weight) not in (int, float)
            or not math.isfinite(obstacle_distance_weight)
            or obstacle_distance_weight < 0.0
        ):
            raise ValueError("Invalid obstacle distance weight")

        if (
            obstacle_distance_weight > 0.0
            and distance_heuristic_weight is None
        ):
            raise ValueError(
                "Obstacle cost requires the shared distance map"
            )

        self._obstacle_distance_weight = obstacle_distance_weight

        if type(adaptive_expansion) is not bool:
            raise TypeError("adaptive_expansion must be bool")

        if (
            adaptive_expansion
            and distance_heuristic_weight is None
        ):
            raise ValueError(
                "Adaptive expansion requires the shared distance map"
            )

        self._adaptive_expansion = adaptive_expansion

        if search_policy not in (
            "AVP_ANALYTIC",
            "AVP_LATTICE",
            "AUTOWARE_LATTICE",
        ):
            raise ValueError("Invalid search policy")

        self._search_policy = search_policy

        self._checker = collision_checker
        self._weights = weights
        self._initial_steering_rad = initial_steering_rad

    def plan(self,start_pose:Pose2D,goal_pose:Pose2D,constraints:PlanningConstraints,
             config:HybridAStarConfig,budget:SharedPlanningBudget)->SearchResult:
        return self.plan_detailed(start_pose,goal_pose,constraints,config,budget).result

    def plan_detailed(self,start_pose:Pose2D,goal_pose:Pose2D,constraints:PlanningConstraints,
                      config:HybridAStarConfig,budget:SharedPlanningBudget,
                      *,attempt_cap_sec:float|None=None)->AnalyticHybridSearchReport:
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

        adaptive_step_count = 0
        adaptive_step_sum = 0.0
        adaptive_step_min = math.inf
        adaptive_step_max = 0.0

        def outcome(status,reason="",path=None,kind=None,source=None,word=None,
                    prefix_length=None,shot_start=None):
            if self._adaptive_expansion and adaptive_step_count > 0:

                print(
                    "Adaptive expansion statistics:",
                    "| nodes:", adaptive_step_count,
                    "| min:", adaptive_step_min,
                    "| max:", adaptive_step_max,
                    "| mean:",
                    adaptive_step_sum / adaptive_step_count,
                    flush=True,
                )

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
        gen=ForwardMotionPrimitiveGenerator(self._checker.kinematics,config,constraints)
        disc=StateDiscretizer(config)
        heuristic=ReedsSheppHeuristic(ReedsSheppSolver(self._checker.kinematics),
                    constraints.goal_position_tolerance_m,config.use_reeds_shepp_heuristic)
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
        if self._distance_heuristic_weight is not None:

            map_started = time.monotonic()

            distance_map = build_collision_free_distance_map(
                self._checker.geometry,
                goal_pose,
                config.xy_resolution_m,
                view,
            )

            if distance_map is None:
                return interrupted(False) or outcome(
                    ModuleStatus.TIMED_OUT,
                    "Distance map interrupted",
                )

            heuristic = AutowareDistanceHeuristic(
                heuristic,
                distance_map,
                self._distance_heuristic_weight,
            )

            print(
                "Search heuristic: AUTOWARE_DIJKSTRA_RS",
                "| weight:", self._distance_heuristic_weight,
                "| map build sec:", time.monotonic()-map_started,
                flush=True,
            )

        if self._obstacle_distance_weight > 0.0:

            footprint = self._checker.geometry.footprint_polygon(
                Pose2D(0.0, 0.0, 0.0)
            )

            xmin, ymin, xmax, ymax = footprint.bounds

            front_m = xmax
            rear_m = -xmin
            half_width_m = 0.5 * (ymax - ymin)

        h=estimate(start_pose)
        if h is None:return interrupted(False) or outcome(ModuleStatus.TIMED_OUT,"Heuristic interrupted")
        root=SearchNode(
            0,
            start_pose,
            disc.key(start_pose),
            0.,
            getattr(h, "cost_m", h.euclidean_m),
            None,
            None,
        )
        nodes={0:root}
        autoware_mode = (
            self._search_policy == "AUTOWARE_LATTICE"
        )

        analytic_enabled = (
            self._search_policy == "AVP_ANALYTIC"
            and config.use_reeds_shepp_expansion
        )

        root_priority = h.priority(0., 0)

        best = {
            root.key: (
                root_priority[0] if autoware_mode else 0.0,
                0,
            )
        }

        heap = [root_priority]
        closed = set()

        print(
            "Search policy:", self._search_policy,
            "| analytic expansion:", analytic_enabled,
            flush=True,
        )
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
            current_best = best.get(node.key)

            if current_best is None or current_best[1] != node_id:
                continue

            if autoware_mode and node.key in closed:
                continue
            if not view.consume_iteration():
                return interrupted() or outcome(ModuleStatus.TIMED_OUT,"Iteration denied")
            expanded+=1

            if autoware_mode:

                closed.add(node.key)

                if goal_met(node.pose):

                    path = ForwardHybridAStarPlanner._reconstruct(
                        nodes,
                        node,
                    )

                    ok = certified(path)

                    stop = interrupted(False)

                    if stop is not None:
                        return stop

                    if ok:
                        return outcome(
                            ModuleStatus.SUCCESS,
                            path=path,
                            kind="LATTICE_GOAL",
                        )

                    continue

            if analytic_enabled and (expanded-1)%ANALYTIC_CADENCE==0:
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

            if self._adaptive_expansion:

                distance_to_goal = math.hypot(
                    node.pose.x - goal_pose.x,
                    node.pose.y - goal_pose.y,
                )

                distance_to_obstacle = (
                    distance_map.clearance_at(node.pose)
                )

                step = adaptive_expansion_distance(
                    distance_to_goal,
                    distance_to_obstacle,
                    primitive_length_m=config.primitive_length_m,
                    grid_resolution_m=config.xy_resolution_m,
                    wheel_base_m=(
                        self._checker.kinematics.vehicle_params.wheel_base
                    ),
                )

                adaptive_step_count += 1
                adaptive_step_sum += step
                adaptive_step_min = min(adaptive_step_min, step)
                adaptive_step_max = max(adaptive_step_max, step)

                primitives = gen.generate(
                    node.pose,
                    distance_m=step,
                )

            else:

                primitives = gen.generate(node.pose)

            for primitive in primitives:
                stop=interrupted(False)
                if stop is not None:return stop
                pose=primitive.end_pose
                key=disc.key(pose)

                previous_steering = (
                    node.incoming.steering_angle_rad
                    if node.incoming is not None
                    else self._initial_steering_rad
                )

                g=steering_aware_cost(
                    node.g_cost,
                    primitive,
                    previous_steering,
                    self._checker.kinematics.vehicle_params.max_steer_angle,
                    self._weights,
                )
                if self._goal_lat_distance_weight > 0.0:

                    g += goal_lateral_distance_cost(
                        pose,
                        goal_pose,
                        weight=self._goal_lat_distance_weight,
                        near_goal_distance_m=3.0,
                    )

                if self._obstacle_distance_weight > 0.0:

                    obstacle_distance, obstacle_angle = (
                        distance_map.obstacle_edt_at(pose)
                    )

                    indexed_yaw = (
                        key[2] * math.tau / disc.heading_bins
                    )

                    g += obstacle_distance_cost(
                        obstacle_distance,
                        obstacle_angle,
                        indexed_yaw,
                        front_m=front_m,
                        rear_m=rear_m,
                        half_width_m=half_width_m,
                        weight=self._obstacle_distance_weight,
                    )

                is_goal=goal_met(pose)
                old=best.get(key)
                if autoware_mode:

                    if key in closed:
                        continue

                elif not is_goal and old is not None and g>=old[0]:
                    continue
                valid=self._checker.check_motion(primitive.start_pose,
                        primitive.signed_distance_m,primitive.steering_angle_rad).is_valid
                stop=interrupted(False)
                if stop is not None:return stop
                if not valid:continue
                # Goal children precede cell pruning (same as PP06).
                if is_goal and not autoware_mode:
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
                child=SearchNode(next_id,pose,key,g,getattr(h, "cost_m", h.euclidean_m),node_id,primitive)
                priority = h.priority(g, child.node_id)

                state_score = (
                    priority[0] if autoware_mode else g
                )

                if (
                    autoware_mode
                    and old is not None
                    and state_score >= old[0]
                ):
                    continue

                next_id+=1

                nodes[child.node_id] = child

                best[key] = (
                    state_score,
                    child.node_id,
                )

                heapq.heappush(heap, priority)
        return interrupted() or outcome(ModuleStatus.FAILURE,"Open set exhausted; no certified forward path")
