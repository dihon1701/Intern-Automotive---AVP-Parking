#!/usr/bin/env python3

"""Bounded local arc smoothing with collision validation."""

import json
import math
import tempfile
import time

import numpy as np
from scipy.optimize import minimize
from pathlib import Path
from rclpy.parameter import Parameter

import constrained_arc_optimizer as opt
import validate_optimized_path as val


TIME_LIMIT = 30.0
MAX_SWEEPS = 2
MAX_ITERATIONS = 60
WINDOW_SIZES = (2, 3, 4)

QUALITY_KEYS = (
    "max_curvature_jump",
    "total_curvature_variation",
    "max_steering_jump_deg",
    "total_steering_variation_deg",
)


class DeadlineReached(Exception):
    pass


def main():

    started = time.monotonic()

    output = Path(tempfile.mkdtemp(
        prefix="b5_local_optimizer_",
        dir=opt.OUTPUT_ROOT,
    ))

    report = {
        "status": "NOT_COMPLETED",
        "trials": [],
        "selected": None,
        "online_budget_validated": False,
        "final_validation_pending": True,
    }

    def deadline():
        if time.monotonic() - started >= TIME_LIMIT:
            raise DeadlineReached()

    points = opt.load_path()

    start = np.array([
        points[0]["x"],
        points[0]["y"],
        points[0]["yaw"],
    ])

    goal = np.array([
        points[-1]["x"],
        points[-1]["y"],
        points[-1]["yaw"],
    ])

    Lb, Kb = opt.extract_arcs(points)

    Lb = np.asarray(Lb, dtype=float)
    Kb = np.asarray(Kb, dtype=float)

    L = Lb.copy()
    K = Kb.copy()

    n = len(L)

    before = opt.metrics(Lb, Kb)

    root = val.ROOT

    config = root / "ros2_ws/src/avp_planning/config"

    map_path = (
        root / "simulation/maps/avp_parking_v1"
        / "avp_parking_v1.osm"
    )

    scenario_path = (
        map_path.parent / "scenarios/default.yaml"
    )

    params = {
        "config_directory": str(config),
        "vehicle_params_path": str(
            config / "vehicle_params.yaml"
        ),
        "map_path": str(map_path),
        "scenario_path": str(scenario_path),
    }

    node = None
    accepted = 0
    trial_id = 0

    val.rclpy.init()

    try:

        node = val.MissionNode(
            parameter_overrides=[
                Parameter(key, value=value)
                for key, value in params.items()
            ]
        )

        request = node.create_planning_request()

        if (
            request.context.config_sha256
            != val.EXPECTED_CONFIG_SHA
            or val.sha256(map_path)
            != val.EXPECTED_MAP_SHA
            or val.sha256(scenario_path)
            != val.EXPECTED_SCENARIO_SHA
            or request.resolved_mission.allowed_parking_ids
            != ("P03",)
            or request.configuration.constraints.motion_policy.name
            != "FORWARD_ONLY"
        ):
            raise RuntimeError("Request identity mismatch")

        checker = val.ContinuousCollisionChecker(
            request
        )

        geometry = checker.geometry

        region = geometry.drivable_region
        boundary = region.boundary
        obstacles = geometry.obstacle_polygons

        area = next(
            a for a in request.map_context.parking_areas
            if a.parking_id == "P03"
        )

        parking_polygon = val.polygon_to_shapely(
            area.boundary
        )

        road_file = val.BASELINE / "road_path.csv"

        if val.sha256(road_file) != val.EXPECTED_ROAD_SHA:
            raise RuntimeError("Road identity mismatch")

        road = val.load_path(road_file)

        best_metrics = before.copy()

        report["baseline_metrics"] = before

        def footprint_at(p):

            return geometry.footprint_polygon(
                val.Pose2D(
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
                or np.max(np.abs(curvatures))
                    > opt.MAX_CURVATURE
                or np.sum(lengths)
                    > opt.MAX_PARKING_LENGTH + 1e-8
            ):
                return None, "KINEMATIC_LIMIT"

            residual = (
                opt.endpoint(start, lengths, curvatures)
                - goal
            )

            if (
                np.linalg.norm(residual[:2]) > 1e-6
                or abs(residual[2]) > 1e-6
            ):
                return None, "GOAL_RESIDUAL"

            candidate = output / "working_candidate.csv"

            opt.export_candidate(
                candidate,
                start,
                lengths,
                curvatures,
            )

            parking = val.load_path(candidate)

            parking_collision = checker.check_path(
                parking
            )

            if not parking_collision.is_valid:
                return None, "PARKING_COLLISION"

            full = val.merge_forward_paths(
                road, parking
            )

            full_collision = checker.check_path(full)

            if not full_collision.is_valid:
                return None, "FULL_COLLISION"

            final_pose = full.points[-1].pose

            pos_error, yaw_error = val.pose_error(
                final_pose,
                request.resolved_mission.goal_pose,
            )

            contained = parking_polygon.covers(
                geometry.footprint_polygon(final_pose)
            )

            if not (
                contained
                and pos_error <= 1e-6
                and yaw_error <= 1e-6
                and full.points[0].pose
                    == request.start_state.pose
                and all(
                    p.direction
                    is val.MovementDirection.FORWARD
                    for p in full.points[:-1]
                )
                and full.points[-1].direction
                    is val.MovementDirection.STATIONARY
                and all(
                    b.accumulated_distance_m
                    > a.accumulated_distance_m
                    for a, b in zip(
                        full.points[:-1],
                        full.points[1:],
                    )
                )
            ):
                return None, "MISSION_VALIDATION"

            metrics = val.path_metrics(full)

            return {
                "parking": parking,
                "full": full,
                "metrics": metrics,
                "goal_position_error_m": pos_error,
                "goal_yaw_error_rad": yaw_error,
                "footprint_contained": contained,
                "parking_collision":
                    val.collision_details(parking_collision),
                "full_collision":
                    val.collision_details(full_collision),
            }, "PASS"

        # Establish the feasible starting point.
        baseline, reason = validate_candidate(L, K)

        print("Baseline validation:", reason)

        if baseline is None:
            report["status"] = "BASELINE_INVALID"
            return

        best_metrics = baseline["metrics"].copy()

        print("Arcs:", n)
        print("Baseline steering TV:",
              best_metrics["total_steering_variation_deg"])

        for sweep in range(1, MAX_SWEEPS + 1):

            deadline()

            print(
                f"\n===== LOCAL SWEEP {sweep} =====",
                flush=True,
            )

            accepted_before = accepted

            jumps = np.abs(
                np.diff(np.concatenate(([0.0], K)))
            )

            priority = np.argsort(-jumps)

            windows = []
            seen = set()

            for index in priority:

                for size in WINDOW_SIZES:

                    a = max(
                        0,
                        min(int(index) - size // 2,
                            n - size),
                    )

                    b = min(n, a + size)

                    if (a, b) not in seen:
                        seen.add((a, b))
                        windows.append((a, b))

            for a, b in windows:

                deadline()

                trial_id += 1

                m = b - a

                local_L = L[a:b].copy()
                local_K = K[a:b].copy()

                # Fix both endpoint poses of this window.
                local_start = opt.endpoint(
                    start, L[:a], K[:a]
                )

                local_goal = opt.endpoint(
                    local_start,
                    local_L,
                    local_K,
                )

                k_in = float(K[a-1]) if a > 0 else 0.0

                k_out = (
                    float(K[b]) if b < n else None
                )

                initial = np.concatenate(
                    (local_L, local_K)
                )

                def local_objective(z):

                    deadline()

                    lengths = z[:m]
                    curvatures = z[m:]

                    sequence = [k_in]
                    sequence.extend(curvatures)

                    if k_out is not None:
                        sequence.append(k_out)

                    changes = np.diff(sequence)

                    return float(
                        opt.W_LENGTH * np.sum(lengths)
                        + opt.W_CURVATURE
                            * np.sum(lengths * curvatures**2)
                        + opt.W_CHANGE
                            * np.sum(changes**2)
                    )

                def endpoint_constraint(z):

                    return (
                        opt.endpoint(
                            local_start,
                            z[:m],
                            z[m:],
                        )
                        - local_goal
                    )

                def length_constraint(z):

                    outside_length = (
                        np.sum(L[:a]) + np.sum(L[b:])
                    )

                    return (
                        opt.MAX_PARKING_LENGTH
                        - outside_length
                        - np.sum(z[:m])
                    )

                # Fixed local sampling fractions.
                fractions = [
                    np.linspace(
                        0.0,
                        1.0,
                        max(2, math.ceil(length / 0.20)) + 1,
                    )
                    for length in local_L
                ]

                def spatial_constraints(z):

                    deadline()

                    pose = local_start.copy()
                    values = []

                    for i in range(m):

                        for fraction in fractions[i]:

                            p = opt.propagate(
                                pose,
                                float(z[i] * fraction),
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

                        pose = opt.propagate(
                            pose,
                            float(z[i]),
                            float(z[m+i]),
                        )

                    return np.asarray(values, dtype=float)

                bounds = [
                    (
                        max(0.05, 0.5 * length),
                        1.5 * length,
                    )
                    for length in local_L
                ] + [
                    (
                        -opt.MAX_CURVATURE,
                        opt.MAX_CURVATURE,
                    )
                    for _ in local_K
                ]

                result = minimize(
                    local_objective,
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

                record = {
                    "trial": trial_id,
                    "sweep": sweep,
                    "window": [a, b],
                    "optimizer_success": bool(result.success),
                    "iterations": int(result.nit),
                    "accepted": False,
                }

                report["trials"].append(record)

                z = result.x

                residual = endpoint_constraint(z)

                if (
                    not np.all(np.isfinite(z))
                    or np.linalg.norm(residual[:2]) > 1e-8
                    or abs(residual[2]) > 1e-8
                ):

                    record["reason"] = "LOCAL_ENDPOINT"

                    print(
                        f"Window {a}:{b} | REJECT endpoint",
                        flush=True,
                    )

                    continue

                candidate_L = L.copy()
                candidate_K = K.copy()

                candidate_L[a:b] = z[:m]
                candidate_K[a:b] = z[m:]

                candidate_metrics = opt.metrics(
                    candidate_L,
                    candidate_K,
                )

                # Require lower total steering variation.
                # Do not allow any other quality metric to worsen.
                improved = (
                    candidate_metrics[
                        "total_steering_variation_deg"
                    ]
                    < best_metrics[
                        "total_steering_variation_deg"
                    ] - 1e-4
                    and all(
                        candidate_metrics[key]
                        <= best_metrics[key] + 1e-8
                        for key in QUALITY_KEYS
                    )
                )

                if not improved:

                    record["reason"] = "NO_QUALITY_GAIN"

                    print(
                        f"Window {a}:{b} | NO IMPROVEMENT",
                        flush=True,
                    )

                    continue

                validated, reason = validate_candidate(
                    candidate_L,
                    candidate_K,
                )

                if validated is None:

                    record["reason"] = reason

                    print(
                        f"Window {a}:{b} | REJECT {reason}",
                        flush=True,
                    )

                    continue

                metrics = validated["metrics"]

                if not (
                    metrics["total_steering_variation_deg"]
                    < best_metrics[
                        "total_steering_variation_deg"
                    ] - 1e-4
                    and all(
                        metrics[key]
                        <= best_metrics[key] + 1e-8
                        for key in QUALITY_KEYS
                    )
                ):

                    record["reason"] = "FINAL_QUALITY_CHECK"

                    continue

                # Accept this local change only after validation.
                L = candidate_L
                K = candidate_K

                best_metrics = metrics.copy()

                accepted += 1

                record["accepted"] = True
                record["reason"] = "PASS"
                record["metrics"] = metrics

                parking_file = (
                    output / f"accepted_parking_{accepted:03d}.csv"
                )

                full_file = (
                    output / f"accepted_full_{accepted:03d}.csv"
                )

                val.export_path(
                    parking_file,
                    validated["parking"],
                )

                val.export_path(
                    full_file,
                    validated["full"],
                )

                targets_met = all(
                    metrics[key] <= 0.5 * before[key]
                    for key in QUALITY_KEYS
                )

                report["selected"] = {
                    "accepted_changes": accepted,
                    "parking_path": str(parking_file),
                    "full_path": str(full_file),
                    "parking_sha256": val.sha256(parking_file),
                    "full_sha256": val.sha256(full_file),
                    "metrics": metrics,
                    "lengths": L.tolist(),
                    "curvatures": K.tolist(),
                    "quality_targets_met": targets_met,
                    "parking_collision":
                        validated["parking_collision"],
                    "full_collision":
                        validated["full_collision"],
                    "footprint_contained":
                        validated["footprint_contained"],
                    "goal_position_error_m":
                        validated["goal_position_error_m"],
                    "goal_yaw_error_rad":
                        validated["goal_yaw_error_rad"],
                }

                report["status"] = "FEASIBLE_LOCAL_IMPROVEMENT"

                print(
                    f"Window {a}:{b} | ACCEPT | "
                    f"Steering TV="
                    f"{metrics['total_steering_variation_deg']:.6f}",
                    flush=True,
                )

                if targets_met:

                    report["status"] = "QUALITY_TARGET_REACHED"

                    return

            if accepted == accepted_before:

                print("No improvement in this sweep")

                break

        if accepted == 0:

            report["status"] = "NO_FEASIBLE_LOCAL_IMPROVEMENT"

    except DeadlineReached:

        report["status"] = (
            "FEASIBLE_LOCAL_IMPROVEMENT_AT_TIMEOUT"
            if accepted > 0
            else "EXPERIMENT_TIMEOUT"
        )

    except Exception as exc:

        report["status"] = "EXPERIMENT_ERROR"
        report["error"] = repr(exc)

        raise

    finally:

        report["elapsed_sec"] = time.monotonic() - started
        report["accepted_changes"] = accepted

        (output / "local_optimization_report.json").write_text(
            json.dumps(report, indent=2) + "\n"
        )

        print("\n===== LOCAL OPTIMIZATION SUMMARY =====")
        print("Status:", report["status"])
        print("Trials:", trial_id)
        print("Accepted changes:", accepted)

        if report["selected"] is not None:

            after = report["selected"]["metrics"]

            print("\n===== BEFORE / AFTER =====")

            for key in (
                "full_length_m",
                "max_abs_curvature",
                *QUALITY_KEYS,
            ):

                old = before[key]
                after_key = (
                    "length_m"
                    if key == "full_length_m"
                    else key
                )

                new = after[after_key]

                reduction = (
                    100.0 * (old - new) / old
                    if old != 0.0 else 0.0
                )

                print(
                    f"{key}: "
                    f"{old:.9f} -> {new:.9f} "
                    f"({reduction:.2f}% reduction)"
                )

            print(
                "Quality targets met:",
                report["selected"]["quality_targets_met"],
            )

            print("Selected:", report["selected"])

        else:

            print("Fallback: original baseline path")

        print("Elapsed:", report["elapsed_sec"])
        print("Evidence:", output)

        if node is not None:
            node.destroy_node()

        val.rclpy.shutdown()


if __name__ == "__main__":
    main()
