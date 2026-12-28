"""Bidirectional Hybrid A* with optional RS analytic expansion.

Experimental reverse-parking search engine.
Preserve the existing S8 forward planner.
"""

import heapq
import math
import time

from ..collision.continuous_collision_checker import (
    ContinuousCollisionChecker,
)

from ..config.configuration import (
    HybridAStarConfig,
    PlanningConstraints,
)

from ..models.enums import (
    ModuleStatus,
    MotionPolicy,
    MovementDirection,
)

from ..models.geometry import Pose2D

from ..planning.search_result import SearchResult

from ..planning.shared_planning_budget import (
    SharedPlanningBudget,
)

from .analytic_hybrid_astar_planner import (
    _DeadlineView,
    ANALYTIC_CADENCE,
    AnalyticHybridSearchReport,
)

from .bidirectional_analytic_expansion import (
    BidirectionalAnalyticExpansion,
    merge_bidirectional_paths,
)

from .hybrid_astar_planner import (
    ForwardHybridAStarPlanner,
)

from .motion_primitive import (
    BidirectionalMotionPrimitiveGenerator,
)

from .steering_cost import (
    SteeringCostWeights,
)

from .bidirectional_motion_cost import (
    BidirectionalCostWeights,
    bidirectional_motion_cost,
)

from .bidirectional_search_state import (
    BidirectionalSearchNode,
    BidirectionalStateDiscretizer,
)

from .reeds_shepp_solver import ReedsSheppSolver

from .reeds_shepp_heuristic import (
    ReedsSheppHeuristic,
)

from .autoware_distance_map import (
    build_collision_free_distance_map,
)

from .autoware_distance_heuristic import (
    AutowareDistanceHeuristic,
)

from .autoware_motion_cost import (
    goal_lateral_distance_cost,
)

from .autoware_expansion_distance import (
    adaptive_expansion_distance,
)


def _should_prune_inverse_motion(
    incoming,
    candidate,
    *,
    is_goal=False,
):
    """Identify an immediate inverse constant-steering motion.

    Require equal signed-distance magnitude and identical steering.
    Different adaptive lengths must not be treated as exact inverses.
    Goal candidates are never pruned by this rule.
    """

    if incoming is None or is_goal:
        return False

    return (
        candidate.start_pose == incoming.end_pose
        and candidate.direction is not incoming.direction
        and candidate.steering_angle_rad
        == incoming.steering_angle_rad
        and candidate.signed_distance_m
        == -incoming.signed_distance_m
    )


class BidirectionalHybridAStarPlanner:
    """Forward/reverse search with optional analytic connections.

    Uses best-g representative replacement and
    goal-child validation before state pruning.

    This is a bounded, resolution-limited feasible-path
    search, not an optimality or completeness guarantee.
    """

    def __init__(
        self,
        collision_checker,
        *,
        include_direction=True,
        steering_weights=SteeringCostWeights(0.5, 0.25),
        bidirectional_weights=BidirectionalCostWeights(0.7, 2.0),
        distance_heuristic_weight=2.0,
        goal_lat_distance_weight=5.0,
        initial_steering_rad=0.0,
        enable_analytic_expansion=False,
        analytic_cadence=ANALYTIC_CADENCE,
        analytic_near_distance_m=10.0,
        analytic_near_cadence=1,
        enable_adaptive_expansion=False,
        enable_inverse_motion_pruning=False,
    ):

        if type(collision_checker) is not ContinuousCollisionChecker:
            raise TypeError(
                "Expected request-bound collision checker"
            )

        if type(include_direction) is not bool:
            raise TypeError(
                "include_direction must be bool"
            )

        if type(steering_weights) is not SteeringCostWeights:
            raise TypeError(
                "Expected SteeringCostWeights"
            )

        if type(bidirectional_weights) is not BidirectionalCostWeights:
            raise TypeError(
                "Expected BidirectionalCostWeights"
            )

        for name, value in (
            ("distance_heuristic_weight", distance_heuristic_weight),
            ("goal_lat_distance_weight", goal_lat_distance_weight),
        ):

            if (
                type(value) not in (int, float)
                or not math.isfinite(value)
                or value < 0.0
            ):
                raise ValueError(f"Invalid {name}")

        if distance_heuristic_weight <= 0.0:
            raise ValueError(
                "Distance heuristic weight must be positive"
            )

        max_steer = (
            collision_checker.kinematics
            .vehicle_params.max_steer_angle
        )

        if (
            type(initial_steering_rad) not in (int, float)
            or not math.isfinite(initial_steering_rad)
            or abs(initial_steering_rad) > max_steer
        ):
            raise ValueError(
                "Invalid initial steering"
            )

        if type(enable_analytic_expansion) is not bool:
            raise TypeError(
                "enable_analytic_expansion must be bool"
            )

        for name, value in (
            ("analytic_cadence", analytic_cadence),
            ("analytic_near_cadence", analytic_near_cadence),
        ):

            if type(value) is not int or value <= 0:

                raise ValueError(
                    f"Invalid {name}"
                )

        if (
            type(analytic_near_distance_m) not in (int, float)
            or not math.isfinite(analytic_near_distance_m)
            or analytic_near_distance_m < 0.0
        ):

            raise ValueError(
                "Invalid analytic near-goal distance"
            )

        if type(enable_adaptive_expansion) is not bool:

            raise TypeError(
                "enable_adaptive_expansion must be bool"
            )

        self._enable_adaptive_expansion = (
            enable_adaptive_expansion
        )

        if type(enable_inverse_motion_pruning) is not bool:

            raise TypeError(
                "enable_inverse_motion_pruning must be bool"
            )

        self._enable_inverse_motion_pruning = (
            enable_inverse_motion_pruning
        )

        self._enable_analytic_expansion = (
            enable_analytic_expansion
        )

        self._analytic_cadence = analytic_cadence

        self._analytic_near_distance_m = (
            analytic_near_distance_m
        )

        self._analytic_near_cadence = (
            analytic_near_cadence
        )

        self._checker = collision_checker

        self._include_direction = include_direction

        self._steering_weights = steering_weights

        self._bidirectional_weights = bidirectional_weights

        self._distance_heuristic_weight = (
            distance_heuristic_weight
        )

        self._goal_lat_distance_weight = (
            goal_lat_distance_weight
        )

        self._initial_steering_rad = initial_steering_rad

    def plan(
        self,
        start_pose: Pose2D,
        goal_pose: Pose2D,
        constraints: PlanningConstraints,
        config: HybridAStarConfig,
        budget: SharedPlanningBudget,
        *,
        attempt_cap_sec=None,
        required_goal_direction=None,
    ) -> SearchResult:

        return self.plan_detailed(
            start_pose,
            goal_pose,
            constraints,
            config,
            budget,
            attempt_cap_sec=attempt_cap_sec,
            required_goal_direction=required_goal_direction,
        ).result

    def plan_detailed(
        self,
        start_pose: Pose2D,
        goal_pose: Pose2D,
        constraints: PlanningConstraints,
        config: HybridAStarConfig,
        budget: SharedPlanningBudget,
        *,
        attempt_cap_sec=None,
        required_goal_direction=None,
    ) -> AnalyticHybridSearchReport:

        started = time.monotonic()
        expanded = 0

        rs_evaluations = 0
        rs_fallbacks = 0

        shots = 0
        shot_successes = 0
        shot_rejections = 0
        shot_interrupted = 0

        adaptive_step_count = 0
        adaptive_step_sum = 0.0
        adaptive_step_min = math.inf
        adaptive_step_max = 0.0

        if (
            type(start_pose) is not Pose2D
            or type(goal_pose) is not Pose2D
        ):
            raise TypeError(
                "Expected Pose2D inputs"
            )

        if (
            type(constraints) is not PlanningConstraints
            or type(config) is not HybridAStarConfig
        ):
            raise TypeError(
                "Expected validated configuration"
            )

        if type(budget) is not SharedPlanningBudget:
            raise TypeError(
                "Expected SharedPlanningBudget"
            )

        if attempt_cap_sec is not None:

            if (
                type(attempt_cap_sec) not in (int, float)
                or not math.isfinite(attempt_cap_sec)
                or attempt_cap_sec <= 0.0
            ):
                raise ValueError(
                    "Invalid attempt cap"
                )

        cap = (
            config.timeout_sec
            if attempt_cap_sec is None
            else min(config.timeout_sec, attempt_cap_sec)
        )

        view = _DeadlineView(
            budget,
            started + cap,
        )

        inverse_pruned = 0

        def outcome(
            status,
            reason="",
            path=None,
            *,
            kind=None,
            source=None,
            word=None,
            prefix_length=None,
            shot_start=None,
        ):

            print(
                "Inverse motion pruning:",
                "| Enabled:",
                self._enable_inverse_motion_pruning,
                "| Pruned:", inverse_pruned,
                flush=True,
            )

            if self._enable_adaptive_expansion:

                print(
                    "Adaptive expansion statistics:",
                    "| Nodes:", adaptive_step_count,
                    "| Min:",
                    (
                        adaptive_step_min
                        if adaptive_step_count
                        else None
                    ),
                    "| Max:",
                    (
                        adaptive_step_max
                        if adaptive_step_count
                        else None
                    ),
                    "| Mean:",
                    (
                        adaptive_step_sum / adaptive_step_count
                        if adaptive_step_count
                        else None
                    ),
                    flush=True,
                )

            return AnalyticHybridSearchReport(
                SearchResult(
                    status,
                    path,
                    expanded,
                    max(0.0, time.monotonic() - started),
                    reason,
                ),
                rs_evaluations,
                rs_fallbacks,
                shots,
                shot_successes,
                shot_rejections,
                shot_interrupted,
                kind,
                source,
                word,
                prefix_length,
                shot_start,
            )

        def interrupted(include_iterations=True):

            if view.is_cancelled():

                return outcome(
                    ModuleStatus.CANCELLED,
                    "Request cancelled",
                )

            if view.remaining_time_sec() <= 0.0:

                return outcome(
                    ModuleStatus.TIMED_OUT,
                    "Shared/local deadline reached",
                )

            if include_iterations and (
                expanded >= config.max_iterations
                or budget.remaining_iterations() <= 0
            ):

                return outcome(
                    ModuleStatus.TIMED_OUT,
                    "Iteration budget exhausted",
                )

            return None

        bound_config = (
            self._checker.geometry.request.configuration
        )

        if (
            constraints != bound_config.constraints
            or config != bound_config.hybrid_astar
        ):

            return outcome(
                ModuleStatus.FAILURE,
                "Configuration differs from bound request",
            )

        generator = BidirectionalMotionPrimitiveGenerator(
            self._checker.kinematics,
            config,
            constraints,
        )

        allowed = generator.movement_directions()

        if required_goal_direction is not None:

            if (
                type(required_goal_direction)
                is not MovementDirection
                or required_goal_direction not in allowed
            ):

                return outcome(
                    ModuleStatus.FAILURE,
                    "Required goal direction violates motion policy",
                )

        discretizer = BidirectionalStateDiscretizer(
            config,
            include_direction=self._include_direction,
        )

        def goal_met(pose, direction):

            if (
                required_goal_direction is not None
                and direction is not required_goal_direction
            ):
                return False

            position_error = math.hypot(
                pose.x - goal_pose.x,
                pose.y - goal_pose.y,
            )

            yaw_error = abs(
                math.remainder(
                    pose.yaw - goal_pose.yaw,
                    math.tau,
                )
            )

            return (
                position_error
                <= constraints.goal_position_tolerance_m
                and yaw_error
                <= constraints.goal_yaw_tolerance_rad
            )

        def certified(path):

            if not path.points:

                return False

            if path.points[0].pose != start_pose:

                return False

            if any(
                point.direction not in allowed
                for point in path.points[:-1]
            ):

                return False

            final_direction = (
                path.points[-2].direction
                if len(path.points) > 1
                else None
            )

            if not goal_met(
                path.points[-1].pose,
                final_direction,
            ):

                return False

            return self._checker.check_path(
                path
            ).is_valid

        stop = interrupted()

        if stop is not None:

            return stop

        valid_start = self._checker.check_pose(
            start_pose
        ).is_valid

        stop = interrupted(False)

        if stop is not None:

            return stop

        if not valid_start:

            return outcome(
                ModuleStatus.FAILURE,
                "Invalid start footprint",
            )

        valid_goal = self._checker.check_pose(
            goal_pose
        ).is_valid

        stop = interrupted(False)

        if stop is not None:

            return stop

        if not valid_goal:

            return outcome(
                ModuleStatus.FAILURE,
                "Invalid goal footprint",
            )

        # Adaptive and analytic expansion are
        # independently configurable.

        analytic_enabled = (
            self._enable_analytic_expansion
            and config.use_reeds_shepp_expansion
        )

        analytic = (
            BidirectionalAnalyticExpansion(self._checker)
            if analytic_enabled
            else None
        )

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

        base_heuristic = ReedsSheppHeuristic(
            ReedsSheppSolver(self._checker.kinematics),
            constraints.goal_position_tolerance_m,
            config.use_reeds_shepp_heuristic,
        )

        heuristic = AutowareDistanceHeuristic(
            base_heuristic,
            distance_map,
            self._distance_heuristic_weight,
        )

        print(
            "Search policy:",
            (
                "BIDIRECTIONAL_ANALYTIC"
                if analytic_enabled
                else "BIDIRECTIONAL_LATTICE"
            ),
            "| State dimension:",
            4 if self._include_direction else 3,
            "| Analytic expansion:", analytic_enabled,
            "| Adaptive expansion:",
            self._enable_adaptive_expansion,
            flush=True,
        )

        if analytic_enabled:

            print(
                "Analytic cadence:",
                self._analytic_cadence,
                "| Near-goal distance:",
                self._analytic_near_distance_m,
                "| Near-goal cadence:",
                self._analytic_near_cadence,
                flush=True,
            )

        print(
            "Search heuristic: AUTOWARE_DIJKSTRA_RS",
            "| Weight:", self._distance_heuristic_weight,
            "| Map build sec:", time.monotonic() - map_started,
            flush=True,
        )

        def estimate(pose):

            nonlocal rs_evaluations, rs_fallbacks

            if interrupted(False) is not None:

                return None

            if config.use_reeds_shepp_heuristic:

                rs_evaluations += 1

            result = heuristic.estimate(
                pose,
                goal_pose,
                budget,
            )

            if (
                result is not None
                and config.use_reeds_shepp_heuristic
                and result.rs_exact_m is None
            ):

                rs_fallbacks += 1

            if interrupted(False) is not None:

                return None

            return result

        h = estimate(start_pose)

        if h is None:

            return interrupted(False) or outcome(
                ModuleStatus.TIMED_OUT,
                "Heuristic interrupted",
            )

        root = BidirectionalSearchNode(
            node_id=0,
            pose=start_pose,
            key=discretizer.key(start_pose),
            g_cost=0.0,
            h_cost=h.cost_m,
            parent_id=None,
            incoming=None,
            direction_distance_m=0.0,
        )

        nodes = {0: root}

        best = {
            root.key: (0.0, 0),
        }

        queue = [
            h.priority(0.0, 0),
        ]

        next_id = 1

        if goal_met(start_pose, None):

            path = ForwardHybridAStarPlanner._reconstruct(
                nodes,
                root,
            )

            valid = certified(path)

            stop = interrupted(False)

            if stop is not None:

                return stop

            if valid:

                return outcome(
                    ModuleStatus.SUCCESS,
                    path=path,
                    kind="ROOT_GOAL",
                )

        while queue:

            stop = interrupted()

            if stop is not None:

                return stop

            _, _, _, node_id = heapq.heappop(queue)

            node = nodes[node_id]

            if best.get(node.key) != (
                node.g_cost,
                node_id,
            ):

                continue

            if not view.consume_iteration():

                return interrupted() or outcome(
                    ModuleStatus.TIMED_OUT,
                    "Iteration denied",
                )

            expanded += 1

            if analytic_enabled:

                goal_distance = math.hypot(
                    node.pose.x - goal_pose.x,
                    node.pose.y - goal_pose.y,
                )

                cadence = (
                    self._analytic_near_cadence
                    if goal_distance <= self._analytic_near_distance_m
                    else self._analytic_cadence
                )

                should_attempt = (
                    (expanded - 1) % cadence == 0
                )

                if should_attempt:

                    shots += 1

                    shot = analytic.expand(
                        node.pose,
                        goal_pose,
                        view,
                        required_goal_direction=required_goal_direction,
                        enabled=True,
                    )

                    if shot.status in (
                        ModuleStatus.CANCELLED,
                        ModuleStatus.TIMED_OUT,
                    ):

                        shot_interrupted += 1

                        return interrupted(False) or outcome(
                            shot.status,
                            shot.reason,
                        )

                    if (
                        view.is_cancelled()
                        or view.remaining_time_sec() <= 0.0
                    ):

                        shot_interrupted += 1

                        return interrupted(False)

                    if shot.status is ModuleStatus.SUCCESS:

                        prefix = (
                            ForwardHybridAStarPlanner._reconstruct(
                                nodes,
                                node,
                            )
                        )

                        try:

                            combined = merge_bidirectional_paths(
                                prefix,
                                shot.path,
                            )

                        except (TypeError, ValueError):

                            combined = None

                        if (
                            view.is_cancelled()
                            or view.remaining_time_sec() <= 0.0
                        ):

                            shot_interrupted += 1

                            return interrupted(False)

                        valid = (
                            combined is not None
                            and certified(combined)
                        )

                        if (
                            view.is_cancelled()
                            or view.remaining_time_sec() <= 0.0
                        ):

                            shot_interrupted += 1

                            return interrupted(False)

                        if valid:

                            shot_successes += 1

                            return outcome(
                                ModuleStatus.SUCCESS,
                                path=combined,
                                kind="ANALYTIC",
                                source=shot.source,
                                word=shot.word,
                                prefix_length=prefix.length_m,
                                shot_start=node.pose,
                            )

                    shot_rejections += 1

            previous_steering = (
                self._initial_steering_rad
                if node.incoming is None
                else node.incoming.steering_angle_rad
            )

            if self._enable_adaptive_expansion:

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

                    primitive_length_m=(
                        config.primitive_length_m
                    ),

                    grid_resolution_m=(
                        config.xy_resolution_m
                    ),

                    wheel_base_m=(
                        self._checker.kinematics
                        .vehicle_params.wheel_base
                    ),
                )

                adaptive_step_count += 1
                adaptive_step_sum += step

                adaptive_step_min = min(
                    adaptive_step_min,
                    step,
                )

                adaptive_step_max = max(
                    adaptive_step_max,
                    step,
                )

                primitives = generator.generate(
                    node.pose,
                    distance_m=step,
                )

            else:

                primitives = generator.generate(
                    node.pose
                )

            for primitive in primitives:

                stop = interrupted(False)

                if stop is not None:

                    return stop

                pose = primitive.end_pose

                if (
                    self._enable_inverse_motion_pruning
                    and _should_prune_inverse_motion(
                        node.incoming,
                        primitive,
                        is_goal=goal_met(
                            pose,
                            primitive.direction,
                        ),
                    )
                ):

                    inverse_pruned += 1
                    continue

                key = discretizer.key(
                    pose,
                    primitive.direction,
                )

                edge = bidirectional_motion_cost(
                    node.g_cost,
                    primitive,
                    previous_steering,
                    self._checker.kinematics.vehicle_params.max_steer_angle,
                    node.direction,
                    node.direction_distance_m,
                    self._steering_weights,
                    self._bidirectional_weights,
                )

                g = edge.g_cost

                if self._goal_lat_distance_weight > 0.0:

                    g += goal_lateral_distance_cost(
                        pose,
                        goal_pose,
                        weight=self._goal_lat_distance_weight,
                        near_goal_distance_m=3.0,
                    )

                is_goal = goal_met(
                    pose,
                    primitive.direction,
                )

                old = best.get(key)

                if (
                    not is_goal
                    and old is not None
                    and g >= old[0]
                ):

                    continue

                valid = self._checker.check_motion(
                    primitive.start_pose,
                    primitive.signed_distance_m,
                    primitive.steering_angle_rad,
                ).is_valid

                stop = interrupted(False)

                if stop is not None:

                    return stop

                if not valid:

                    continue

                if is_goal:

                    child = BidirectionalSearchNode(
                        node_id=next_id,
                        pose=pose,
                        key=key,
                        g_cost=g,
                        h_cost=0.0,
                        parent_id=node_id,
                        incoming=primitive,

                        direction_distance_m=(
                            edge.direction_distance_m
                        ),
                    )

                    next_id += 1

                    path = ForwardHybridAStarPlanner._reconstruct(
                        nodes,
                        child,
                    )

                    valid = certified(path)

                    stop = interrupted(False)

                    if stop is not None:

                        return stop

                    if valid:

                        return outcome(
                            ModuleStatus.SUCCESS,
                            path=path,
                            kind="LATTICE_GOAL",
                        )

                    continue

                h = estimate(pose)

                if h is None:

                    return interrupted(False) or outcome(
                        ModuleStatus.TIMED_OUT,
                        "Heuristic interrupted",
                    )

                child = BidirectionalSearchNode(
                    node_id=next_id,
                    pose=pose,
                    key=key,
                    g_cost=g,
                    h_cost=h.cost_m,
                    parent_id=node_id,
                    incoming=primitive,

                    direction_distance_m=(
                        edge.direction_distance_m
                    ),
                )

                next_id += 1

                nodes[child.node_id] = child

                best[key] = (
                    g,
                    child.node_id,
                )

                heapq.heappush(
                    queue,
                    h.priority(g, child.node_id),
                )

        return interrupted() or outcome(
            ModuleStatus.FAILURE,
            "Open set exhausted; no certified bidirectional path",
        )
