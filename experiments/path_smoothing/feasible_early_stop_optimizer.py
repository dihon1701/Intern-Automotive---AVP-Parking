#!/usr/bin/env python3

"""Spatially constrained P03 arc optimization."""

import json
import math
import tempfile
import time

from pathlib import Path

import numpy as np
from scipy.optimize import minimize

import constrained_arc_optimizer as opt
import validate_optimized_path as val

from rclpy.parameter import Parameter


CONSTRAINT_STEP = 0.20
OBSTACLE_CLEARANCE = 0.001

MAX_ROUNDS = 1
MAX_ITERATIONS = 150
EXPERIMENT_TIMEOUT = 30.0
REGION_CLEARANCE = 0.005
CHECK_EVERY = 5


class ExperimentTimeout(Exception):
    pass


class QualityTargetReached(Exception):
    pass


def main():

    started = time.monotonic()

    output = Path(tempfile.mkdtemp(
        prefix="b5_early_stop_",
        dir=opt.OUTPUT_ROOT,
    ))

    report = {
        "status": "NOT_COMPLETED",
        "selected": None,
        "rounds": [],
        "online_budget_validated": False,
    }

    def deadline():
        if time.monotonic() - started > EXPERIMENT_TIMEOUT:
            raise ExperimentTimeout(
                "Offline experiment deadline reached"
            )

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

    n = len(Lb)

    baseline_z = np.concatenate((Lb, Kb))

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

        before = opt.metrics(Lb, Kb)

        # Verify the reconstructed baseline once.
        print("===== BASELINE ARC RECONSTRUCTION =====")

        baseline_file = (
            output / "reconstructed_baseline.csv"
        )

        opt.export_candidate(
            baseline_file, start, Lb, Kb
        )

        baseline_path = val.load_path(baseline_file)

        baseline_collision = checker.check_path(
            baseline_path
        )

        print("Baseline collision:", baseline_collision)

        report["reconstructed_baseline_collision"] = (
            val.collision_details(baseline_collision)
        )

        if not baseline_collision.is_valid:
            report["status"] = (
                "BASELINE_RECONSTRUCTION_INVALID"
            )
            return

        # Fixed normalized sample fractions for each arc.
        # Their count remains unchanged within each SLSQP run.
        fractions = []

        for length in Lb:
            count = max(
                2,
                math.ceil(length / CONSTRAINT_STEP),
            )

            fractions.append(
                list(np.linspace(0.0, 1.0, count + 1))
            )

        def sampled_poses(z):
            L = z[:n]
            K = z[n:]

            pose = start.copy()

            for i in range(n):

                for fraction in fractions[i]:

                    p = opt.propagate(
                        pose,
                        float(L[i] * fraction),
                        float(K[i]),
                    )

                    yield i, fraction, p

                pose = opt.propagate(
                    pose,
                    float(L[i]),
                    float(K[i]),
                )

        def footprint_at(p):
            return geometry.footprint_polygon(
                val.Pose2D(
                    float(p[0]),
                    float(p[1]),
                    float(p[2]),
                )
            )

        def region_constraint(footprint):

            if region.covers(footprint):
                return (
                    footprint.distance(boundary)
                    - REGION_CLEARANCE
                )

            outside_area = (
                footprint.difference(region).area
            )

            return (
                -math.sqrt(max(outside_area, 0.0))
                - REGION_CLEARANCE
            )

        def obstacle_constraint(footprint, obstacle):

            if footprint.intersects(obstacle):

                overlap = (
                    footprint.intersection(obstacle).area
                )

                return (
                    -math.sqrt(max(overlap, 0.0))
                    - OBSTACLE_CLEARANCE
                )

            return (
                footprint.distance(obstacle)
                - OBSTACLE_CLEARANCE
            )

        def spatial_constraints(z):

            deadline()

            values = []

            for _, _, pose in sampled_poses(z):

                footprint = footprint_at(pose)

                values.append(
                    region_constraint(footprint)
                )

                for _, obstacle in obstacles:

                    values.append(
                        obstacle_constraint(
                            footprint,
                            obstacle,
                        )
                    )

            return np.asarray(values, dtype=float)

        def objective(z):

            deadline()

            L = z[:n]
            K = z[n:]

            changes = np.diff(
                np.concatenate(([0.0], K))
            )

            return float(
                opt.W_LENGTH * np.sum(L)
                + opt.W_CURVATURE * np.sum(L * K**2)
                + opt.W_CHANGE * np.sum(changes**2)
            )

        def goal_constraint(z):

            return opt.endpoint(
                start, z[:n], z[n:]
            ) - goal

        def length_constraint(z):

            return (
                opt.MAX_PARKING_LENGTH
                - np.sum(z[:n])
            )

        bounds = [
            (0.25 * length, 2.0 * length)
            for length in Lb
        ] + [
            (
                -opt.MAX_CURVATURE,
                opt.MAX_CURVATURE,
            )
            for _ in Kb
        ]

        constraints = [
            {
                "type": "eq",
                "fun": goal_constraint,
            },
            {
                "type": "ineq",
                "fun": length_constraint,
            },
            {
                "type": "ineq",
                "fun": spatial_constraints,
            },
        ]

        print("\n===== SPATIAL CONSTRAINTS =====")

        initial_values = spatial_constraints(
            baseline_z
        )

        print("Arcs:", n)
        print("Variables:", 2*n)
        print("Obstacles:", len(obstacles))
        print("Constraint poses:", sum(map(len, fractions)))
        print("Spatial inequalities:", len(initial_values))
        print("Baseline minimum constraint:",
              float(np.min(initial_values)))

        report["baseline_minimum_constraint"] = (
            float(np.min(initial_values))
        )

        current = baseline_z.copy()

        best_tv = before[
            "total_steering_variation_deg"
        ]

        def inspect_iterate(z, iteration):

            deadline()

            if not np.all(np.isfinite(z)):
                return

            L = z[:n]
            K = z[n:]

            residual = goal_constraint(z)

            if (
                np.linalg.norm(residual[:2]) > 1e-6
                or abs(residual[2]) > 1e-6
                or np.any(L <= 0.0)
                or np.max(np.abs(K)) > opt.MAX_CURVATURE
                or np.sum(L) > opt.MAX_PARKING_LENGTH + 1e-8
            ):
                return

            metrics = opt.metrics(L, K)

            keys = (
                "max_curvature_jump",
                "total_curvature_variation",
                "max_steering_jump_deg",
                "total_steering_variation_deg",
            )

            if not all(
                metrics[key] < before[key]
                for key in keys
            ):
                return

            candidate = (
                output / f"iterate_{iteration:04d}.csv"
            )

            opt.export_candidate(
                candidate, start, L, K
            )

            parking = val.load_path(candidate)

            parking_collision = checker.check_path(parking)

            print(
                f"Iteration {iteration} collision: "
                f"{parking_collision.is_valid}",
                flush=True,
            )

            if not parking_collision.is_valid:
                return

            full = val.merge_forward_paths(
                road, parking
            )

            full_collision = checker.check_path(full)

            final_pose = full.points[-1].pose

            pos_error, yaw_error = val.pose_error(
                final_pose,
                request.resolved_mission.goal_pose,
            )

            contained = parking_polygon.covers(
                geometry.footprint_polygon(final_pose)
            )

            if not (
                full_collision.is_valid
                and contained
                and pos_error <= 1e-6
                and yaw_error <= 1e-6
                and full.points[0].pose
                    == request.start_state.pose
                and all(
                    p.direction
                    is val.MovementDirection.FORWARD
                    for p in full.points[:-1]
                )
            ):
                return

            metrics = val.path_metrics(full)

            if not all(
                metrics[key] < before[key]
                for key in keys
            ):
                return

            selected = report["selected"]

            if selected is not None:
                previous_tv = selected["metrics"][
                    "total_steering_variation_deg"
                ]

                if (
                    metrics["total_steering_variation_deg"]
                    >= previous_tv
                ):
                    return

            parking_file = (
                output / f"feasible_parking_{iteration:04d}.csv"
            )

            full_file = (
                output / f"feasible_full_{iteration:04d}.csv"
            )

            val.export_path(parking_file, parking)
            val.export_path(full_file, full)

            targets_met = all(
                metrics[key] <= 0.5 * before[key]
                for key in keys
            )

            report["selected"] = {
                "iteration": iteration,
                "parking_path": str(parking_file),
                "full_path": str(full_file),
                "parking_sha256": val.sha256(parking_file),
                "full_sha256": val.sha256(full_file),
                "metrics": metrics,
                "parking_collision": val.collision_details(
                    parking_collision
                ),
                "full_collision": val.collision_details(
                    full_collision
                ),
                "goal_position_error_m": pos_error,
                "goal_yaw_error_rad": yaw_error,
                "footprint_contained": contained,
                "quality_targets_met": targets_met,
            }

            report["status"] = "FEASIBLE_IMPROVEMENT_FOUND"

            print(
                f"FEASIBLE ITERATE {iteration}",
                flush=True,
            )

            print(
                "Steering TV:",
                metrics["total_steering_variation_deg"],
                flush=True,
            )

            print(
                "All quality targets met:",
                targets_met,
                flush=True,
            )

            if targets_met:
                raise QualityTargetReached()

        for round_id in range(1, MAX_ROUNDS + 1):

            deadline()

            print(
                f"\n===== OPTIMIZATION ROUND {round_id} =====",
                flush=True,
            )

            round_started = time.monotonic()

            iteration = 0

            def callback(z):
                nonlocal iteration

                deadline()

                iteration += 1

                if iteration % CHECK_EVERY == 0:
                    inspect_iterate(z, iteration)

                if iteration % 10 == 0:
                    print(
                        f"Iteration {iteration}: "
                        f"objective={objective(z):.6f}",
                        flush=True,
                    )

            result = minimize(
                objective,
                current,
                method="SLSQP",
                bounds=bounds,
                constraints=constraints,
                callback=callback,
                options={
                    "maxiter": MAX_ITERATIONS,
                    "ftol": 1e-8,
                    "disp": True,
                },
            )

            L = result.x[:n]
            K = result.x[n:]

            residual = goal_constraint(result.x)

            min_spatial = float(
                np.min(spatial_constraints(result.x))
            )

            numeric_valid = (
                np.all(np.isfinite(result.x))
                and np.linalg.norm(residual[:2]) <= 1e-6
                and abs(residual[2]) <= 1e-6
                and np.all(L > 0)
                and np.max(np.abs(K))
                    <= opt.MAX_CURVATURE
                and np.sum(L)
                    <= opt.MAX_PARKING_LENGTH + 1e-8
                and min_spatial >= -1e-8
            )

            record = {
                "round": round_id,
                "optimizer_success": bool(result.success),
                "optimizer_message": str(result.message),
                "iterations": int(result.nit),
                "numeric_valid": bool(numeric_valid),
                "minimum_spatial_constraint": min_spatial,
                "metrics": opt.metrics(L, K),
                "feasible": False,
            }

            report["rounds"].append(record)

            print("Optimizer success:", result.success)
            print("Numeric constraints:", bool(numeric_valid))
            print("Minimum spatial constraint:", min_spatial)

            for key, value in record["metrics"].items():
                print(f"{key}: {value}")

            invalid_pose = None

            if numeric_valid:

                candidate_file = (
                    output / f"candidate_round_{round_id}.csv"
                )

                opt.export_candidate(
                    candidate_file, start, L, K
                )

                parking = val.load_path(candidate_file)

                full = val.merge_forward_paths(
                    road, parking
                )

                parking_collision = checker.check_path(
                    parking
                )

                full_collision = checker.check_path(full)

                print("Parking collision:", parking_collision)
                print("Full collision:", full_collision)

                final_pose = full.points[-1].pose

                position_error, yaw_error = val.pose_error(
                    final_pose,
                    request.resolved_mission.goal_pose,
                )

                contained = parking_polygon.covers(
                    geometry.footprint_polygon(final_pose)
                )

                metrics = val.path_metrics(full)

                improved = all(
                    metrics[key] < before[key]
                    for key in (
                        "max_curvature_jump",
                        "total_curvature_variation",
                        "max_steering_jump_deg",
                        "total_steering_variation_deg",
                    )
                )

                valid = (
                    parking_collision.is_valid
                    and full_collision.is_valid
                    and contained
                    and position_error <= 1e-6
                    and yaw_error <= 1e-6
                    and full.points[0].pose
                        == request.start_state.pose
                    and all(
                        p.direction
                        is val.MovementDirection.FORWARD
                        for p in full.points[:-1]
                    )
                    and improved
                )

                record.update({
                    "parking_collision":
                        val.collision_details(
                            parking_collision
                        ),
                    "full_collision":
                        val.collision_details(
                            full_collision
                        ),
                    "goal_position_error_m": position_error,
                    "goal_yaw_error_rad": yaw_error,
                    "footprint_contained": contained,
                    "full_metrics": metrics,
                    "feasible": bool(valid),
                })

                print("Goal footprint:", contained)
                print("Feasible improved path:", bool(valid))

                tv = metrics[
                    "total_steering_variation_deg"
                ]

                if valid and tv < best_tv:

                    best_tv = tv

                    parking_file = (
                        output
                        / f"selected_parking_r{round_id}.csv"
                    )

                    full_file = (
                        output
                        / f"selected_full_r{round_id}.csv"
                    )

                    val.export_path(parking_file, parking)
                    val.export_path(full_file, full)

                    report["selected"] = {
                        "round": round_id,
                        "parking_path": str(parking_file),
                        "full_path": str(full_file),
                        "parking_sha256":
                            val.sha256(parking_file),
                        "full_sha256":
                            val.sha256(full_file),
                        "metrics": metrics,
                    }

                    report["status"] = (
                        "FEASIBLE_IMPROVEMENT_FOUND"
                    )

                    record["elapsed_sec"] = (
                        time.monotonic() - round_started
                    )

                    print("Selected steering TV:", tv)
                    break

                invalid_pose = (
                    parking_collision.first_invalid_pose
                    or full_collision.first_invalid_pose
                )

            record["elapsed_sec"] = (
                time.monotonic() - round_started
            )

            # Refine constraints near a witnessed invalid pose.
            # If none is available, refine all arc intervals.
            if round_id < MAX_ROUNDS:

                if invalid_pose is not None:

                    nearest = min(
                        sampled_poses(result.x),
                        key=lambda item: math.hypot(
                            item[2][0] - invalid_pose.x,
                            item[2][1] - invalid_pose.y,
                        ),
                    )

                    index = nearest[0]

                    refine_indices = range(
                        max(0, index - 1),
                        min(n, index + 2),
                    )

                else:
                    refine_indices = range(n)

                for index in refine_indices:

                    old = sorted(fractions[index])

                    midpoints = [
                        (a+b)/2.0
                        for a, b in zip(old[:-1], old[1:])
                    ]

                    fractions[index] = sorted(
                        set(old + midpoints)
                    )

                print(
                    "Refined constraint poses:",
                    sum(map(len, fractions)),
                )

                current = (
                    result.x.copy()
                    if numeric_valid
                    else baseline_z.copy()
                )

        if report["selected"] is None:
            report["status"] = (
                "NO_FEASIBLE_IMPROVEMENT"
            )

    except QualityTargetReached:

        report["status"] = "QUALITY_TARGET_REACHED"

    except ExperimentTimeout as exc:

        report["status"] = (
            "FEASIBLE_IMPROVEMENT_FOUND_AT_TIMEOUT"
            if report["selected"] is not None
            else "EXPERIMENT_TIMEOUT"
        )

        report["message"] = str(exc)

    except Exception as exc:

        report["status"] = "EXPERIMENT_ERROR"
        report["error"] = repr(exc)
        raise

    finally:

        report["elapsed_sec"] = (
            time.monotonic() - started
        )

        report["final_validation_pending"] = True

        (output / "spatial_report.json").write_text(
            json.dumps(report, indent=2) + "\n"
        )

        print("\n===== FINAL SUMMARY =====")
        print("Status:", report["status"])
        print("Selected:", report["selected"])
        print("Elapsed:", report["elapsed_sec"])
        print("Evidence:", output)

        if node is not None:
            node.destroy_node()

        val.rclpy.shutdown()


if __name__ == "__main__":
    main()
