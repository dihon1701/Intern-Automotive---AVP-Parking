"""Interactive forward and reverse parking planning pipeline."""

import math
import time

from dataclasses import dataclass

from ..models.enums import (
    ModuleStatus,
    MovementDirection,
    ParkingMode,
    MotionPolicy,
)
from ..models.path import PlanningPath

from ..global_planner.lanelet_global_route_planner import (
    LaneletGlobalRoutePlanner,
)

from ..parking_planner.lanelet_transition_generator import (
    LaneletTransitionGenerator,
)

from ..parking_planner.steering_aware_hybrid_astar_planner import (
    SteeringAwareHybridAStarPlanner,
)

from ..parking_planner.steering_cost import (
    SteeringCostWeights,
)

from ..parking_planner.analytic_hybrid_astar_planner import (
    AnalyticHybridAStarPlanner,
    merge_forward_paths,
)

from ..global_planner.reference_road_path_planner import (
    ReferenceRoadPathPlanner,
)

from ..global_planner.forward_road_connector import (
    ForwardRoadConnector,
)

from ..collision.continuous_collision_checker import (
    ContinuousCollisionChecker,
)

from ..collision.collision_geometry import (
    polygon_to_shapely,
)

from ..scenario.runtime_map_repository import (
    RuntimeMapRepository,
)

from ..parking_planner.bidirectional_hybrid_astar_planner import (
    BidirectionalHybridAStarPlanner,
)

from ..parking_planner.bidirectional_motion_cost import (
    BidirectionalCostWeights,
)

from ..scenario.runtime_drop_off import (
    validate_drop_off,
)

from .shared_planning_budget import SharedPlanningBudget


@dataclass(frozen=True, slots=True)
class RuntimePlanningResult:

    revision: int
    request_id: str
    status: str
    reason: str
    elapsed_sec: float

    road_path: PlanningPath | None = None
    parking_path: PlanningPath | None = None
    full_path: PlanningPath | None = None

    route_ids: tuple = ()
    transition_id: str = ""

    goal_position_error_m: float | None = None
    goal_yaw_error_rad: float | None = None

    parking_mode: ParkingMode = ParkingMode.FORWARD


class RuntimePlanningPipeline:

    def __init__(self, repository):
        self._repository = repository

    def plan(self, snapshot, *, started=None):

        if started is None:
            started = time.monotonic()

        request = snapshot.request
        cfg = request.configuration
        goal = request.resolved_mission.goal_pose

        parking_mode = (
            request.resolved_mission.mission.parking_mode
        )

        budget = SharedPlanningBudget.from_configuration(
            cfg,
            request_started_monotonic=started,
        )

        def finish(status, reason="", **kwargs):
            return RuntimePlanningResult(
                revision=snapshot.revision,
                request_id=request.context.request_id,
                status=status,
                reason=reason,
                elapsed_sec=time.monotonic()-started,
                parking_mode=parking_mode,
                **kwargs,
            )

        def stopped():
            return (
                budget.is_cancelled()
                or budget.is_exhausted()
            )

        def interrupted():
            if budget.is_cancelled():
                return finish(
                    "CANCELLED", "Planning cancelled"
                )
            return finish(
                "TIMED_OUT", "Shared budget exhausted"
            )

        if parking_mode is ParkingMode.FORWARD:

            if (
                cfg.constraints.motion_policy
                is not MotionPolicy.FORWARD_ONLY
            ):

                return finish(
                    "FAILURE",
                    "Forward parking requires FORWARD_ONLY",
                )

        elif parking_mode is ParkingMode.REVERSE:

            if (
                cfg.constraints.motion_policy
                is not MotionPolicy.FORWARD_REVERSE
            ):

                return finish(
                    "FAILURE",
                    "Reverse parking requires FORWARD_REVERSE",
                )

        else:

            return finish(
                "FAILURE",
                "Unsupported runtime parking mode",
            )

        repository = RuntimeMapRepository(
            self._repository,
            request.map_context,
        )

        checker = ContinuousCollisionChecker(request)

        if stopped():
            return interrupted()

        if parking_mode is ParkingMode.REVERSE:

            print(
                "Runtime parking mode: REVERSE",
                "| Planner: R4_OPTIMIZED_REVERSE",
                flush=True,
            )

            return self._plan_reverse(
                request,
                checker,
                budget,
                finish,
                interrupted,
            )

        global_result = LaneletGlobalRoutePlanner(
            sampling_interval_m=0.25,
        ).plan_candidates(
            request, repository, budget
        )

        if global_result.status is not ModuleStatus.SUCCESS:
            return finish(
                global_result.status.name,
                global_result.reason,
            )

        generator = LaneletTransitionGenerator(
            repository,
            sampling_interval_m=0.5,
        )

        road_planner = ReferenceRoadPathPlanner()

        road_connector = ForwardRoadConnector(
            repository,
            checker,
        )
        parking_planner = AnalyticHybridAStarPlanner(
            checker
        )

        candidates = []

        for route in global_result.candidates:

            if stopped():
                return interrupted()

            reference = route.reference_path

            transitions = generator.generate(
                request,
                reference,
                checker,
                budget,
            )

            for transition in transitions:
                candidates.append(
                    (reference, transition)
                )

        print(
            "Global routes:",
            len(global_result.candidates),
            flush=True,
        )

        print(
            "Transition candidates:",
            len(candidates),
            flush=True,
        )

        # Prefer shorter, geometrically favorable
        # transitions using the existing priority score.
        # Geometry-guided transition ranking.
        # Experimental heuristic calibrated from P03.
        vehicle = cfg.vehicle_params

        min_turn_radius = (
            vehicle.wheel_base
            / math.tan(vehicle.max_steer_angle)
        )

        preferred_lead = 1.66 * min_turn_radius

        def transition_rank(item):

            reference, transition = item
            pose = transition.pose

            dx = goal.x - pose.x
            dy = goal.y - pose.y

            longitudinal = (
                dx * math.cos(pose.yaw)
                + dy * math.sin(pose.yaw)
            )

            lead_error = abs(
                longitudinal - preferred_lead
            )

            return (
                lead_error,
                transition.priority_score,
                len(reference.lanelet_ids),
            )

        candidates.sort(key=transition_rank)

        # Prefer spatially diverse transition candidates.
        # Keep the original best-ranked candidate first.
        diversity_distance_m = 2.0

        diverse_candidates = []
        deferred_candidates = []

        for item in candidates:

            _, transition = item
            pose = transition.pose

            sufficiently_different = all(
                math.hypot(
                    pose.x - selected.pose.x,
                    pose.y - selected.pose.y,
                ) >= diversity_distance_m

                for _, selected in diverse_candidates
            )

            if sufficiently_different:
                diverse_candidates.append(item)
            else:
                deferred_candidates.append(item)

        candidates = (
            diverse_candidates
            + deferred_candidates
        )

        print(
            "Transition diversity distance:",
            diversity_distance_m,
            "m",
            flush=True,
        )

        print(
            "Diverse candidates:",
            len(diverse_candidates),
            flush=True,
        )

        print(
            "Deferred candidates:",
            len(deferred_candidates),
            flush=True,
        )

        for rank, (_, transition) in enumerate(
            diverse_candidates[:6],
            start=1,
        ):
            print(
                "Diverse rank:",
                rank,
                "| ID:", transition.candidate_id,
                "| pose:", transition.pose,
                flush=True,
            )


        print(
            "Minimum turning radius:",
            round(min_turn_radius, 3),
            flush=True,
        )

        print(
            "Preferred transition lead:",
            round(preferred_lead, 3),
            flush=True,
        )

        if candidates:
            reference, transition = candidates[0]

            print(
                "Preferred transition pose:",
                transition.pose,
                flush=True,
            )

            print(
                "Preferred transition ID:",
                transition.candidate_id,
                flush=True,
            )

        target_id = (
            request.resolved_mission
            .mission.target_parking_id
        )

        target_area = next(
            area
            for area in request.map_context.parking_areas
            if area.parking_id == target_id
        )

        target_polygon = polygon_to_shapely(
            target_area.boundary
        )

        last_reason = "No valid transition candidate"

        attempted_poses = set()
        hybrid_attempt_count = 0
        g2_normal_fallback_used = False
        local_timeout_seen = False
        reference_assisted_attempted = False


        # Bounded direct analytic screening, followed by
        # the original Hybrid A* search.
        screening_deadline = (
            time.monotonic()
            + min(
                0.0,
                budget.remaining_time_sec() * 0.15,
            )
        )

        attempts = (
            [
                ("ANALYTIC", reference, transition)
                for reference, transition in candidates[:8]
            ]
            if cfg.hybrid_astar.use_reeds_shepp_expansion
            else []
        )

        attempts.extend(
            ("HYBRID", reference, transition)
            for reference, transition in candidates
        )

        for index, (stage, reference, transition) in enumerate(
            attempts, start=1
        ):

            if (
                stage == "ANALYTIC"
                and time.monotonic() >= screening_deadline
            ):
                continue

            if stopped():
                return interrupted()

            print(
                f"{stage} attempt {index}/{len(attempts)}:",
                reference.lanelet_ids,
                transition.candidate_id,
                flush=True,
            )

            assisted_parking = None
            connector_failed = False

            road = road_planner.plan(
                request,
                reference,
                transition,
                budget,
            )

            if (
                road.status is ModuleStatus.FAILURE
                and road.reason ==
                    "Off-centerline or heading connection deferred to PP05"
            ):

                print(
                    "Start pose connection required:",
                    request.start_state.pose,
                    "| transition:", transition.candidate_id,
                    flush=True,
                )

                road = road_connector.plan(
                    request,
                    reference,
                    transition,
                    budget,
                )

                connector_failed = (
                    road.status is ModuleStatus.FAILURE
                )

                if road.status is ModuleStatus.SUCCESS:
                    print(
                        "Road connector: SUCCESS",
                        flush=True,
                    )
                else:
                    print(
                        "Road connector:",
                        road.status.name,
                        "| reason:", road.reason,
                        flush=True,
                    )

            # Reference-assisted parking is restricted to
            # near-start candidates in the actual drop-off lane.
            if (
                stage == "HYBRID"
                and connector_failed
                and not reference_assisted_attempted
                and hybrid_attempt_count == 0
                and 0.0 <= transition.route_distance_m <= 1.0
                and transition.lanelet_id
                    in request.resolved_mission.approach_lanelet_ids
                and transition.lanelet_id == reference.lanelet_ids[0]
                and cfg.hybrid_astar.use_reeds_shepp_expansion
                and not stopped()
            ):

                from ..scenario.runtime_drop_off import (
                    validate_drop_off,
                )

                from ..parking_planner.reference_assisted_parking import (
                    ReferenceAssistedParking,
                )

                from ..models.path import PathPoint

                from .search_result import SearchResult

                try:

                    zone = validate_drop_off(
                        repository,
                        checker,
                        request,
                    )

                except ValueError:

                    zone = None

                available = budget.remaining_time_sec() - 0.5

                if (
                    zone is not None
                    and zone.lanelet_id == transition.lanelet_id
                    and available > 0.0
                ):

                    reference_assisted_attempted = True

                    assisted_started = time.monotonic()

                    print(
                        "REFERENCE ASSISTED FALLBACK: START",
                        "| transition:", transition.candidate_id,
                        "| nominal pose:", transition.pose,
                        flush=True,
                    )

                    reference_cap = min(
                        0.5 * cfg.hybrid_astar.timeout_sec,
                        available,
                    )

                    reference_search = parking_planner.plan_detailed(
                        transition.pose,
                        goal,
                        cfg.constraints,
                        cfg.hybrid_astar,
                        budget,
                        attempt_cap_sec=reference_cap,
                        heading_aware=False,
                    ).result

                    print(
                        "Reference search:",
                        reference_search.status.name,
                        "| expanded:",
                        reference_search.expanded_states,
                        flush=True,
                    )

                    if (
                        reference_search.status
                        is ModuleStatus.TIMED_OUT
                    ):
                        local_timeout_seen = True

                    if (
                        reference_search.status
                        is ModuleStatus.SUCCESS
                        and not stopped()
                    ):

                        assisted_path = (
                            ReferenceAssistedParking(checker).connect(
                                request,
                                reference_search.path,
                                budget,
                            )
                        )

                        if assisted_path is not None and not stopped():

                            # A direct assisted maneuver begins
                            # at the actual vehicle start pose.
                            stationary_road = PlanningPath((
                                PathPoint(
                                    pose=request.start_state.pose,
                                    direction=MovementDirection.STATIONARY,
                                    curvature=0.0,
                                    accumulated_distance_m=0.0,
                                ),
                            ))

                            road = SearchResult(
                                ModuleStatus.SUCCESS,
                                stationary_road,
                                0,
                                0.0,
                                "",
                            )

                            assisted_parking = SearchResult(
                                ModuleStatus.SUCCESS,
                                assisted_path,
                                reference_search.expanded_states,
                                time.monotonic() - assisted_started,
                                "",
                            )

                            print(
                                "REFERENCE ASSISTED FALLBACK: SUCCESS",
                                flush=True,
                            )

                    if assisted_parking is None:

                        print(
                            "REFERENCE ASSISTED FALLBACK: "
                            "NO VALID CONNECTION",
                            flush=True,
                        )

            if road.status is not ModuleStatus.SUCCESS:
                last_reason = road.reason

                print(
                    "Road planning rejected:",
                    transition.candidate_id,
                    "| reason:", road.reason,
                    flush=True,
                )

                continue

            if not checker.check_path(road.path).is_valid:
                last_reason = "Road collision validation failed"
                continue

            # Parking must start at the actual road endpoint.
            parking_start = road.path.points[-1].pose

            if transition.route_distance_m == 0.0:
                print(
                    "Direct parking from actual start:",
                    parking_start,
                    flush=True,
                )

            if stopped():
                return interrupted()

            if assisted_parking is not None:

                parking = assisted_parking

            else:
                if stage == "ANALYTIC":

                    cap = min(
                        0.3,
                        screening_deadline - time.monotonic(),
                        budget.remaining_time_sec(),
                    )

                    if cap <= 0.0:
                        continue

                    detailed = parking_planner.plan_detailed(
                        parking_start,
                        goal,
                        cfg.constraints,
                        cfg.hybrid_astar,
                        budget,
                        attempt_cap_sec=cap,
                        analytic_only=True,
                    )

                else:

                    pose = parking_start

                    pose_key = (
                        pose.x,
                        pose.y,
                        pose.yaw,
                    )

                    if pose_key in attempted_poses:
                        print(
                            "Duplicate transition pose: SKIPPED",
                            transition.candidate_id,
                            flush=True,
                        )
                        continue

                    remaining = budget.remaining_time_sec()

                    # Keep a small reserve for final validation.
                    available = remaining - 0.25

                    if available <= 0.0:
                        return interrupted()

                    if hybrid_attempt_count == 0:

                        first_candidate_cap = (
                            0.5 * cfg.hybrid_astar.timeout_sec
                        )

                        attempt_cap = min(
                            first_candidate_cap,
                            available,
                        )

                    else:
                        attempt_cap = available

                    attempted_poses.add(pose_key)
                    hybrid_attempt_count += 1

                    print(
                        "Hybrid attempt:",
                        hybrid_attempt_count,
                        "| transition:", transition.candidate_id,
                        "| pose:", pose,
                        "| cap:", round(attempt_cap, 3),
                        "| remaining:", round(remaining, 3),
                        flush=True,
                    )

                    initial_steering = 0.0

                    if len(road.path.points) > 1:

                        initial_steering = math.atan(
                            cfg.vehicle_params.wheel_base
                            * road.path.points[-2].curvature
                        )

                    optimized_planner = (
                        SteeringAwareHybridAStarPlanner(
                            checker,
                            weights=SteeringCostWeights(
                                0.5, 0.25
                            ),
                            initial_steering_rad=initial_steering,
                            distance_heuristic_weight=2.0,
                            goal_lat_distance_weight=5.0,
                            obstacle_distance_weight=0.0,
                            adaptive_expansion=False,
                            search_policy="AVP_LATTICE",
                        )
                    )

                    print(
                        "Parking planner: A1_FIXED_LATTICE",
                        "| initial steering:", initial_steering,
                        flush=True,
                    )

                    detailed = optimized_planner.plan_detailed(
                        parking_start,
                        goal,
                        cfg.constraints,
                        cfg.hybrid_astar,
                        budget,
                        attempt_cap_sec=attempt_cap,
                    )

                    primary = detailed.result

                    print(
                        "A1 search result:",
                        primary.status.name,
                        "| expanded:", primary.expanded_states,
                        "| elapsed:", primary.elapsed_sec,
                        flush=True,
                    )

                    if primary.status is ModuleStatus.TIMED_OUT:
                        local_timeout_seen = True

                    primary_valid = (
                        primary.status is ModuleStatus.SUCCESS
                        and primary.path is not None
                        and bool(primary.path.points)
                        and target_polygon.covers(
                            checker.geometry.footprint_polygon(
                                primary.path.points[-1].pose
                            )
                        )
                    )

                    if not primary_valid:

                        fallback_available = (
                            budget.remaining_time_sec() - 0.25
                        )

                        if (
                            not g2_normal_fallback_used
                            and primary.status is not ModuleStatus.CANCELLED
                            and not stopped()
                            and fallback_available > 0.0
                        ):

                            g2_normal_fallback_used = True

                            fallback_cap = min(
                                0.5 * cfg.hybrid_astar.timeout_sec,
                                fallback_available,
                            )

                            print(
                                "G2 NORMAL FALLBACK: START",
                                "| transition:", transition.candidate_id,
                                "| A1 status:", primary.status.name,
                                "| cap:", fallback_cap,
                                flush=True,
                            )

                            detailed = parking_planner.plan_detailed(
                                parking_start,
                                goal,
                                cfg.constraints,
                                cfg.hybrid_astar,
                                budget,
                                attempt_cap_sec=fallback_cap,
                                heading_aware=False,
                            )

                            print(
                                "G2 NORMAL FALLBACK:",
                                detailed.result.status.name,
                                flush=True,
                            )

                        elif primary.status is ModuleStatus.SUCCESS:

                            last_reason = (
                                "A1 target footprint validation failed"
                            )

                            continue

                    else:

                        print(
                            "Parking planner selected: A1_FIXED_LATTICE",
                            flush=True,
                        )

                    if detailed.result.status is ModuleStatus.TIMED_OUT:
                        local_timeout_seen = True

                parking = detailed.result

            print(
                "Parking search:",
                stage,
                parking.status.name,
                "expanded=", parking.expanded_states,
                "elapsed=", parking.elapsed_sec,
                flush=True,
            )

            if parking.status is not ModuleStatus.SUCCESS:
                last_reason = parking.reason
                continue

            if not checker.check_path(parking.path).is_valid:
                last_reason = "Parking collision validation failed"
                continue

            full = merge_forward_paths(
                road.path,
                parking.path,
            )

            if full.points[0].pose != request.start_state.pose:
                last_reason = "Start pose mismatch"
                continue

            if any(
                point.direction is not MovementDirection.FORWARD
                for point in full.points[:-1]
            ):
                last_reason = "Non-forward segment"
                continue

            final_pose = full.points[-1].pose

            position_error = math.hypot(
                final_pose.x-goal.x,
                final_pose.y-goal.y,
            )

            yaw_error = abs(
                math.remainder(
                    final_pose.yaw-goal.yaw,
                    math.tau,
                )
            )

            if (
                position_error
                > cfg.constraints.goal_position_tolerance_m
                or yaw_error
                > cfg.constraints.goal_yaw_tolerance_rad
            ):
                last_reason = "Goal tolerance exceeded"
                continue

            footprint = checker.geometry.footprint_polygon(
                final_pose
            )

            if not target_polygon.covers(footprint):
                last_reason = "Final footprint outside target"
                continue

            if not checker.check_path(full).is_valid:
                last_reason = "Full path collision validation failed"
                continue

            if stopped():
                return interrupted()

            return finish(
                "SUCCESS",
                road_path=road.path,
                parking_path=parking.path,
                full_path=full,
                route_ids=reference.lanelet_ids,
                transition_id=(
                    "REFERENCE_ASSISTED:" + transition.candidate_id
                    if assisted_parking is not None
                    else transition.candidate_id
                ),
                goal_position_error_m=position_error,
                goal_yaw_error_rad=yaw_error,
            )

        if stopped():
            return interrupted()

        if local_timeout_seen:
            return finish(
                "TIMED_OUT",
                "One or more candidate searches reached their local deadline",
            )

        return finish("FAILURE", last_reason)

    def _plan_reverse(
        self,
        request,
        checker,
        budget,
        finish,
        interrupted,
    ):
        """Plan a complete reverse-parking maneuver from actual start.

        This branch performs freespace parking planning.
        No separate Lanelet route or road transition is manufactured.
        """

        cfg = request.configuration

        start = request.start_state.pose

        resolved = request.resolved_mission

        goal = resolved.goal_pose

        target = resolved.mission.target_parking_id

        def deadline_reached():

            return (
                budget.is_cancelled()
                or budget.remaining_time_sec() <= 0.0
            )


        # Only the certified R4 analytic configuration is selected.

        if not (
            cfg.hybrid_astar.use_reeds_shepp_heuristic
            and cfg.hybrid_astar.use_reeds_shepp_expansion
        ):

            return finish(
                "FAILURE",
                "Reverse runtime requires enabled "
                "Reeds-Shepp heuristic and expansion",
            )


        if deadline_reached():

            return interrupted()


        # Enforce authorized AVP entry conditions.

        try:

            validate_drop_off(
                self._repository,
                checker,
                request,
            )

        except ValueError as exc:

            return finish(
                "FAILURE",
                str(exc),
            )


        if deadline_reached():

            return interrupted()


        if resolved.allowed_parking_ids != (target,):

            return finish(
                "FAILURE",
                "Reverse parking requires one permitted target",
            )


        area = next(
            (
                item
                for item in request.map_context.parking_areas
                if item.parking_id == target
            ),
            None,
        )

        if area is None:

            return finish(
                "FAILURE",
                "Reverse target parking geometry not found",
            )

        target_polygon = polygon_to_shapely(
            area.boundary
        )


        # Selected R4_OPTIMIZED_REVERSE profile.

        planner = BidirectionalHybridAStarPlanner(
            checker,

            include_direction=True,

            steering_weights=SteeringCostWeights(
                0.5, 0.25
            ),

            bidirectional_weights=BidirectionalCostWeights(
                0.7, 2.0
            ),

            distance_heuristic_weight=2.0,

            goal_lat_distance_weight=5.0,

            initial_steering_rad=0.0,

            enable_analytic_expansion=True,

            analytic_cadence=64,

            analytic_near_distance_m=10.0,

            analytic_near_cadence=1,

            enable_adaptive_expansion=False,

            enable_inverse_motion_pruning=True,
        )

        report = planner.plan_detailed(
            start,
            goal,
            cfg.constraints,
            cfg.hybrid_astar,
            budget,
            required_goal_direction=(
                MovementDirection.REVERSE
            ),
        )

        result = report.result

        print(
            "Reverse search:",
            result.status.name,
            "| Expanded:", result.expanded_states,
            "| Elapsed:", result.elapsed_sec,
            "| Solution:", report.solution_kind,
            "| Analytic word:", report.analytic_word,
            flush=True,
        )


        if deadline_reached():

            return interrupted()


        if result.status is not ModuleStatus.SUCCESS:

            return finish(
                result.status.name,
                result.reason,
            )


        path = result.path

        if (
            path is None

            or len(path.points) < 2

            or path.length_m <= 0.0
        ):

            return finish(
                "FAILURE",
                "Reverse path is empty or stationary",
            )


        points = path.points

        if points[0].pose != start:

            return finish(
                "FAILURE",
                "Reverse path start pose mismatch",
            )


        if any(
            point.direction not in (
                MovementDirection.FORWARD,
                MovementDirection.REVERSE,
            )
            for point in points[:-1]
        ):

            return finish(
                "FAILURE",
                "Reverse path contains invalid direction",
            )


        if (
            points[-2].direction
            is not MovementDirection.REVERSE
        ):

            return finish(
                "FAILURE",
                "Reverse path final movement is not REVERSE",
            )


        if (
            points[-1].direction
            is not MovementDirection.STATIONARY
        ):

            return finish(
                "FAILURE",
                "Reverse path terminal sentinel is invalid",
            )


        end = points[-1].pose

        position_error = math.hypot(
            end.x-goal.x,
            end.y-goal.y,
        )

        yaw_error = abs(
            math.remainder(
                end.yaw-goal.yaw,
                math.tau,
            )
        )


        if (
            position_error
            > cfg.constraints.goal_position_tolerance_m

            or yaw_error
            > cfg.constraints.goal_yaw_tolerance_rad
        ):

            return finish(
                "FAILURE",
                "Reverse goal tolerance exceeded",
            )


        footprint = (
            checker.geometry.footprint_polygon(end)
        )

        if not target_polygon.covers(footprint):

            return finish(
                "FAILURE",
                "Reverse final footprint outside target",
            )


        if not checker.check_path(path).is_valid:

            return finish(
                "FAILURE",
                "Reverse full path collision validation failed",
            )


        # A successful last granted expansion remains valid.
        # Cancellation and time limits still apply.

        if deadline_reached():

            return interrupted()


        return finish(
            "SUCCESS",
            road_path=None,
            parking_path=path,
            full_path=path,
            route_ids=(),
            transition_id="",
            goal_position_error_m=position_error,
            goal_yaw_error_rad=yaw_error,
        )


    def _optimize_reverse_path(
        self,
        request,
        baseline,
        *,
        deadline_monotonic,
    ):

        from ..path_smoothing.bidirectional_local_arc_optimizer import (
            BidirectionalLocalArcOptimizer,
        )

        from ..path_smoothing.local_arc_optimizer import (
            SmoothingResult,
        )

        from ..path_smoothing.path_metrics import (
            quality_targets_met,
        )

        if baseline.full_path is None:
            raise ValueError(
                "Missing reverse baseline path"
            )

        print(
            "Reverse smoothing: BIDIRECTIONAL_LOCAL_ARC",
            flush=True,
        )

        reverse_result = (
            BidirectionalLocalArcOptimizer().optimize(
                request,
                baseline.full_path,
                deadline_monotonic=deadline_monotonic,
            )
        )

        optimized = reverse_result.optimized_path

        targets_met = (
            optimized is not None
            and quality_targets_met(
                reverse_result.selected_metrics,
                reverse_result.baseline_metrics,
            )
        )

        print(
            "Reverse smoothing result:",
            reverse_result.status,
            "| Trials:", reverse_result.trials,
            "| Accepted:", reverse_result.accepted_changes,
            "| Optimized:", optimized is not None,
            "| Elapsed:", reverse_result.elapsed_sec,
            flush=True,
        )

        # Adapt the certified R8 result to the existing
        # runtime smoothing contract. A missing optimized
        # path explicitly retains the original baseline.
        return SmoothingResult(
            status=reverse_result.status,
            elapsed_sec=reverse_result.elapsed_sec,
            trials=reverse_result.trials,
            accepted_changes=reverse_result.accepted_changes,
            baseline_metrics=dict(
                reverse_result.baseline_metrics
            ),
            selected_metrics=dict(
                reverse_result.selected_metrics
            ),
            optimized_parking_path=optimized,
            optimized_full_path=optimized,
            targets_met=targets_met,
        )


    def plan_with_smoothing(
        self,
        snapshot,
        *,
        started=None,
        enable_smoothing=True,
    ):

        from ..path_smoothing.local_arc_optimizer import (
            LocalArcOptimizer,
        )

        if started is None:
            started = time.monotonic()

        baseline = self.plan(
            snapshot,
            started=started,
        )

        if baseline.status != "SUCCESS":
            return baseline, None

        if not enable_smoothing:
            return baseline, None

        request = snapshot.request

        overall_deadline = (
            started
            + request.configuration
                .mission_execution.overall_timeout_sec
        )

        # Reserve 0.5 seconds for result handling.
        smoothing_deadline = overall_deadline - 0.5

        if time.monotonic() >= smoothing_deadline:
            return baseline, None

        try:

            if (
                request.resolved_mission.mission.parking_mode
                is ParkingMode.REVERSE
            ):

                smoothing = self._optimize_reverse_path(
                    request,
                    baseline,
                    deadline_monotonic=smoothing_deadline,
                )

            else:

                smoothing = LocalArcOptimizer().optimize(
                    request,
                    baseline.road_path,
                    baseline.parking_path,
                    baseline.full_path,
                    deadline_monotonic=smoothing_deadline,
                )

        except Exception as exc:

            print(
                "Smoothing error; retaining validated baseline:",
                repr(exc),
                flush=True,
            )

            return baseline, None

        if time.monotonic() >= overall_deadline:

            print(
                "Overall deadline exceeded; result is late",
                flush=True,
            )

            return finish_late_result(baseline, started), None

        return baseline, smoothing


def finish_late_result(baseline, started):

    from dataclasses import replace

    return replace(
        baseline,
        status="TIMED_OUT",
        reason="Overall mission deadline exceeded",
        elapsed_sec=time.monotonic()-started,
        road_path=None,
        parking_path=None,
        full_path=None,
    )
