"""Request-scoped local arc optimization."""

import math
import time

from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize

from ..models.geometry import Pose2D
from ..models.path import PlanningPath
from ..models.enums import MovementDirection

from ..collision.continuous_collision_checker import (
    ContinuousCollisionChecker,
)

from ..collision.collision_geometry import (
    polygon_to_shapely,
)

from ..parking_planner.analytic_hybrid_astar_planner import (
    merge_forward_paths,
)

from .arc_geometry import (
    extract_arcs,
    propagate,
    endpoint,
    build_path,
)

from .path_metrics import (
    curvature_metrics,
    path_metrics,
    quality_improved,
    quality_targets_met,
)


W_LENGTH = 1.0
W_CURVATURE = 1.0
W_CHANGE = 20.0

MAX_SWEEPS = 2
MAX_ITERATIONS = 60
WINDOW_SIZES = (2, 3, 4)


class DeadlineReached(Exception):
    pass


@dataclass(frozen=True, slots=True)
class SmoothingResult:

    status: str
    elapsed_sec: float
    trials: int
    accepted_changes: int
    baseline_metrics: dict
    selected_metrics: dict

    optimized_parking_path: PlanningPath | None
    optimized_full_path: PlanningPath | None

    targets_met: bool


class LocalArcOptimizer:

    def optimize(
        self,
        request,
        road_path,
        parking_path,
        full_path,
        *,
        deadline_monotonic,
    ):

        started = time.monotonic()

        vehicle = request.configuration.vehicle_params

        wheelbase = vehicle.wheel_base

        max_curvature = (
            math.tan(vehicle.max_steer_angle)
            / wheelbase
        )

        max_parking_length = (
            1.10 * full_path.length_m
            - road_path.length_m
        )

        before = path_metrics(full_path, wheelbase)
        best_metrics = before.copy()

        best_parking = None
        best_full = None

        accepted = 0
        trials = 0

        def deadline():

            if time.monotonic() >= deadline_monotonic:
                raise DeadlineReached()

        def finish(status):

            return SmoothingResult(
                status=status,
                elapsed_sec=time.monotonic()-started,
                trials=trials,
                accepted_changes=accepted,
                baseline_metrics=before,
                selected_metrics=best_metrics,
                optimized_parking_path=best_parking,
                optimized_full_path=best_full,
                targets_met=(
                    accepted > 0
                    and quality_targets_met(best_metrics, before)
                ),
            )

        try:

            deadline()

            checker = ContinuousCollisionChecker(request)
            geometry = checker.geometry

            region = geometry.drivable_region
            boundary = region.boundary
            obstacles = geometry.obstacle_polygons

            target_id = (
                request.resolved_mission
                .mission.target_parking_id
            )

            area = next(
                a for a in request.map_context.parking_areas
                if a.parking_id == target_id
            )

            target_polygon = polygon_to_shapely(area.boundary)

            mission_goal = request.resolved_mission.goal_pose

            start_pose = parking_path.points[0].pose
            end_pose = parking_path.points[-1].pose

            start = np.array([
                start_pose.x,
                start_pose.y,
                start_pose.yaw,
            ])

            L, K = extract_arcs(parking_path)

            n = len(L)

            if n < 2:
                return finish("INSUFFICIENT_ARCS")

            # Use the actual road curvature sequence,
            # including the incoming parking seam.
            road_curvatures = [
                p.curvature
                for p in road_path.points[:-1]
            ]

            incoming_k = (
                road_curvatures[-1]
                if road_curvatures else 0.0
            )

            reconstructed_goal = endpoint(start, L, K)

            goal = np.array([
                end_pose.x,
                end_pose.y,
                reconstructed_goal[2]
                + math.remainder(
                    end_pose.yaw-reconstructed_goal[2],
                    math.tau,
                ),
            ])

            def footprint_at(p):

                return geometry.footprint_polygon(
                    Pose2D(
                        float(p[0]),
                        float(p[1]),
                        float(p[2]),
                    )
                )

            def validate_candidate(lengths, curvatures):

                deadline()

                if (
                    not np.all(np.isfinite(lengths))
                    or not np.all(np.isfinite(curvatures))
                    or np.any(lengths <= 0.0)
                    or np.max(np.abs(curvatures)) > max_curvature
                    or np.sum(lengths) > max_parking_length + 1e-8
                ):
                    return None

                residual = (
                    endpoint(start, lengths, curvatures)
                    - goal
                )

                if (
                    np.linalg.norm(residual[:2]) > 1e-6
                    or abs(residual[2]) > 1e-6
                ):
                    return None

                parking = build_path(
                    start_pose,
                    lengths,
                    curvatures,
                )

                deadline()

                if not checker.check_path(parking).is_valid:
                    return None

                deadline()

                full = merge_forward_paths(
                    road_path,
                    parking,
                )

                if not checker.check_path(full).is_valid:
                    return None

                deadline()

                final = full.points[-1].pose

                pos_error = math.hypot(
                    final.x-mission_goal.x,
                    final.y-mission_goal.y,
                )

                yaw_error = abs(math.remainder(
                    final.yaw-mission_goal.yaw,
                    math.tau,
                ))

                constraints = request.configuration.constraints

                if not (
                    pos_error
                        <= constraints.goal_position_tolerance_m
                    and yaw_error
                        <= constraints.goal_yaw_tolerance_rad
                    and math.hypot(
                        final.x - end_pose.x,
                        final.y - end_pose.y,
                    ) <= 1e-6
                    and abs(math.remainder(
                        final.yaw - end_pose.yaw,
                        math.tau,
                    )) <= 1e-6
                    and target_polygon.covers(
                        geometry.footprint_polygon(final)
                    )
                    and full.points[0].pose
                        == request.start_state.pose
                    and all(
                        p.direction is MovementDirection.FORWARD
                        for p in full.points[:-1]
                    )
                    and full.points[-1].direction
                        is MovementDirection.STATIONARY
                    and full.length_m
                        <= 1.10 * full_path.length_m + 1e-8
                ):
                    return None

                metrics = path_metrics(full, wheelbase)

                deadline()

                return parking, full, metrics

            # The baseline is already validated by
            # RuntimePlanningPipeline. Verify that the
            # arc representation can also be reconstructed.
            if validate_candidate(L, K) is None:
                return finish("ARC_RECONSTRUCTION_INVALID")

            print("Smoothing arcs:", n, flush=True)

            for sweep in range(MAX_SWEEPS):

                deadline()

                accepted_before = accepted

                jumps = np.abs(np.diff(
                    np.concatenate(([incoming_k], K))
                ))

                priority = np.argsort(-jumps)

                windows = []
                seen = set()

                for index in priority:

                    for size in WINDOW_SIZES:

                        if size > n:
                            continue

                        a = max(
                            0,
                            min(int(index)-size//2, n-size),
                        )

                        b = min(n, a+size)

                        if (a, b) not in seen:
                            seen.add((a, b))
                            windows.append((a, b))

                for a, b in windows:

                    deadline()

                    trials += 1
                    m = b-a

                    local_L = L[a:b].copy()
                    local_K = K[a:b].copy()

                    local_start = endpoint(
                        start, L[:a], K[:a]
                    )

                    local_goal = endpoint(
                        local_start, local_L, local_K
                    )

                    k_in = (
                        float(K[a-1])
                        if a > 0 else incoming_k
                    )

                    k_out = (
                        float(K[b])
                        if b < n else None
                    )

                    initial = np.concatenate(
                        (local_L, local_K)
                    )

                    def objective(z):

                        deadline()

                        lengths = z[:m]
                        curvatures = z[m:]

                        sequence = [k_in]
                        sequence.extend(curvatures)

                        if k_out is not None:
                            sequence.append(k_out)

                        changes = np.diff(sequence)

                        return float(
                            W_LENGTH * np.sum(lengths)
                            + W_CURVATURE
                              * np.sum(lengths*curvatures**2)
                            + W_CHANGE * np.sum(changes**2)
                        )

                    def endpoint_constraint(z):

                        deadline()

                        return (
                            endpoint(
                                local_start,
                                z[:m],
                                z[m:],
                            )
                            - local_goal
                        )

                    def length_constraint(z):

                        deadline()

                        outside_length = (
                            np.sum(L[:a]) + np.sum(L[b:])
                        )

                        return (
                            max_parking_length
                            - outside_length
                            - np.sum(z[:m])
                        )

                    fractions = [
                        np.linspace(
                            0.0,
                            1.0,
                            max(2, math.ceil(length/0.20))+1,
                        )
                        for length in local_L
                    ]

                    def spatial_constraints(z):

                        deadline()

                        pose = local_start.copy()
                        values = []

                        for i in range(m):

                            for fraction in fractions[i]:

                                deadline()

                                p = propagate(
                                    pose,
                                    float(z[i]*fraction),
                                    float(z[m+i]),
                                )

                                footprint = footprint_at(p)

                                if region.covers(footprint):

                                    values.append(
                                        footprint.distance(boundary)
                                    )

                                else:

                                    values.append(
                                        -math.sqrt(
                                            footprint.difference(
                                                region
                                            ).area
                                        )
                                    )

                                for _, obstacle in obstacles:

                                    if footprint.intersects(obstacle):

                                        values.append(
                                            -math.sqrt(
                                                footprint.intersection(
                                                    obstacle
                                                ).area
                                            ) - 0.001
                                        )

                                    else:

                                        values.append(
                                            footprint.distance(
                                                obstacle
                                            ) - 0.001
                                        )

                            pose = propagate(
                                pose,
                                float(z[i]),
                                float(z[m+i]),
                            )

                        return np.asarray(values, dtype=float)

                    bounds = [
                        (
                            max(0.05, 0.5*length),
                            1.5*length,
                        )
                        for length in local_L
                    ] + [
                        (-max_curvature, max_curvature)
                        for _ in local_K
                    ]

                    if any(lo > hi for lo, hi in bounds):
                        continue

                    result = minimize(
                        objective,
                        initial,
                        method="SLSQP",
                        bounds=bounds,
                        constraints=[
                            {
                                "type": "eq",
                                "fun": endpoint_constraint,
                            },
                            {
                                "type": "ineq",
                                "fun": length_constraint,
                            },
                            {
                                "type": "ineq",
                                "fun": spatial_constraints,
                            },
                        ],
                        options={
                            "maxiter": MAX_ITERATIONS,
                            "ftol": 1e-8,
                            "disp": False,
                        },
                    )

                    deadline()

                    z = result.x

                    if not np.all(np.isfinite(z)):
                        continue

                    residual = endpoint_constraint(z)

                    if (
                        np.linalg.norm(residual[:2]) > 1e-8
                        or abs(residual[2]) > 1e-8
                    ):
                        continue

                    candidate_L = L.copy()
                    candidate_K = K.copy()

                    candidate_L[a:b] = z[:m]
                    candidate_K[a:b] = z[m:]

                    estimated_metrics = curvature_metrics(
                        road_curvatures + candidate_K.tolist(),
                        wheelbase,
                    )

                    if not quality_improved(
                        estimated_metrics, best_metrics
                    ):
                        continue

                    validated = validate_candidate(
                        candidate_L,
                        candidate_K,
                    )

                    if validated is None:

                        print(
                            f"Window {a}:{b} | REJECT",
                            flush=True,
                        )

                        continue

                    parking, full, metrics = validated

                    if not quality_improved(
                        metrics, best_metrics
                    ):
                        continue

                    deadline()

                    # Commit only a fully validated candidate.
                    L = candidate_L
                    K = candidate_K

                    best_parking = parking
                    best_full = full
                    best_metrics = metrics.copy()

                    accepted += 1

                    print(
                        f"Window {a}:{b} | ACCEPT | "
                        f"Steering TV="
                        f"{metrics['total_steering_variation_deg']:.6f}",
                        flush=True,
                    )

                    if quality_targets_met(best_metrics, before):
                        return finish("QUALITY_TARGET_REACHED")

                if accepted == accepted_before:
                    break

            return finish(
                "FEASIBLE_LOCAL_IMPROVEMENT"
                if accepted else "NO_FEASIBLE_IMPROVEMENT"
            )

        except DeadlineReached:

            return finish(
                "FEASIBLE_IMPROVEMENT_AT_TIMEOUT"
                if accepted else "SMOOTHING_TIMEOUT"
            )
