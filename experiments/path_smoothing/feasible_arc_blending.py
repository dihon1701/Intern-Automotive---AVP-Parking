#!/usr/bin/env python3

"""Find a smoother, collision-valid P03 arc path."""

import json
import math
import tempfile
import time

from pathlib import Path

import numpy as np
from scipy.optimize import minimize

import constrained_arc_optimizer as optimizer
import validate_optimized_path as validator

from rclpy.parameter import Parameter


SOURCE_REPORT = (
    Path.home()
    / "avp_planning_evidence/path_smoothing"
    / "b5_arc_optimizer_knmue6y6"
    / "optimization_report.json"
)

ALPHAS = [
    0.90,
    0.75,
    0.60,
    0.45,
    0.30,
    0.20,
    0.10,
    0.05,
]


def main():
    started = time.monotonic()

    source = json.loads(
        SOURCE_REPORT.read_text()
    )

    Lb = np.array(source["original_lengths"])
    Kb = np.array(source["original_curvatures"])

    Lo = np.array(source["optimized_lengths"])
    Ko = np.array(source["optimized_curvatures"])

    n = len(Lb)

    baseline = optimizer.load_path()

    start = np.array([
        baseline[0]["x"],
        baseline[0]["y"],
        baseline[0]["yaw"],
    ])

    goal = np.array([
        baseline[-1]["x"],
        baseline[-1]["y"],
        baseline[-1]["yaw"],
    ])

    root = validator.ROOT

    config = root / "ros2_ws/src/avp_planning/config"

    map_path = (
        root / "simulation/maps/avp_parking_v1"
        / "avp_parking_v1.osm"
    )

    params = {
        "config_directory": str(config),
        "vehicle_params_path": str(
            config / "vehicle_params.yaml"
        ),
        "map_path": str(map_path),
        "scenario_path": str(
            map_path.parent / "scenarios/default.yaml"
        ),
    }

    output = Path(tempfile.mkdtemp(
        prefix="b5_feasible_blending_",
        dir=optimizer.OUTPUT_ROOT,
    ))

    bounds = [
        (0.25 * length, 2.0 * length)
        for length in Lb
    ] + [
        (
            -optimizer.MAX_CURVATURE,
            optimizer.MAX_CURVATURE,
        )
        for _ in Kb
    ]

    def goal_constraint(z):
        return optimizer.endpoint(
            start, z[:n], z[n:]
        ) - goal

    def length_constraint(z):
        return (
            optimizer.MAX_PARKING_LENGTH
            - np.sum(z[:n])
        )

    constraints = [
        {
            "type": "eq",
            "fun": goal_constraint,
        },
        {
            "type": "ineq",
            "fun": length_constraint,
        },
    ]

    records = []
    feasible = []

    validator.rclpy.init()
    node = None

    try:
        node = validator.MissionNode(
            parameter_overrides=[
                Parameter(key, value=value)
                for key, value in params.items()
            ]
        )

        request = node.create_planning_request()

        if (
            request.context.config_sha256
            != validator.EXPECTED_CONFIG_SHA
            or validator.sha256(map_path)
            != validator.EXPECTED_MAP_SHA
            or validator.sha256(
                map_path.parent / "scenarios/default.yaml"
            ) != validator.EXPECTED_SCENARIO_SHA
            or request.resolved_mission.allowed_parking_ids
            != ("P03",)
            or request.configuration.constraints.motion_policy.name
            != "FORWARD_ONLY"
        ):
            raise RuntimeError("Request identity mismatch")

        checker = validator.ContinuousCollisionChecker(
            request
        )

        geometry = validator.CollisionGeometry(request)

        area = next(
            a for a in request.map_context.parking_areas
            if a.parking_id == "P03"
        )

        polygon = validator.polygon_to_shapely(
            area.boundary
        )

        road_file = validator.BASELINE / "road_path.csv"

        if (
            validator.sha256(road_file)
            != validator.EXPECTED_ROAD_SHA
        ):
            raise RuntimeError("Road identity mismatch")

        road = validator.load_path(road_file)

        before = optimizer.metrics(Lb, Kb)

        for alpha in ALPHAS:
            print(
                f"\n===== ALPHA {alpha:.2f} =====",
                flush=True,
            )

            case_started = time.monotonic()

            L_target = (1-alpha)*Lb + alpha*Lo
            K_target = (1-alpha)*Kb + alpha*Ko

            initial = np.concatenate(
                (L_target, K_target)
            )

            def objective(z):
                dl = (
                    (z[:n] - L_target)
                    / np.maximum(Lb, 0.1)
                )

                dk = (
                    (z[n:] - K_target)
                    / optimizer.MAX_CURVATURE
                )

                return float(
                    np.sum(dl**2) + np.sum(dk**2)
                )

            result = minimize(
                objective,
                initial,
                method="SLSQP",
                bounds=bounds,
                constraints=constraints,
                options={
                    "maxiter": 300,
                    "ftol": 1e-10,
                    "disp": False,
                },
            )

            L = result.x[:n]
            K = result.x[n:]

            residual = goal_constraint(result.x)

            position_error = float(
                np.linalg.norm(residual[:2])
            )

            yaw_error = float(abs(residual[2]))

            metrics = optimizer.metrics(L, K)

            record = {
                "alpha": alpha,
                "optimizer_success": bool(result.success),
                "position_error_m": position_error,
                "yaw_error_rad": yaw_error,
                "metrics": metrics,
                "feasible": False,
            }

            numeric_valid = (
                result.success
                and np.all(np.isfinite(result.x))
                and position_error <= 1e-6
                and yaw_error <= 1e-6
                and np.all(L > 0)
                and np.max(np.abs(K))
                    <= optimizer.MAX_CURVATURE + 1e-9
                and np.sum(L)
                    <= optimizer.MAX_PARKING_LENGTH + 1e-8
            )

            print("Optimizer success:", result.success)
            print("Numeric constraints:", bool(numeric_valid))

            if numeric_valid:
                candidate_file = (
                    output / f"candidate_{alpha:.2f}.csv"
                )

                optimizer.export_candidate(
                    candidate_file, start, L, K
                )

                parking = validator.load_path(
                    candidate_file
                )

                full = validator.merge_forward_paths(
                    road, parking
                )

                parking_collision = checker.check_path(
                    parking
                )

                full_collision = checker.check_path(full)

                final_pose = full.points[-1].pose

                goal_pos, goal_yaw = validator.pose_error(
                    final_pose,
                    request.resolved_mission.goal_pose,
                )

                footprint = geometry.footprint_polygon(
                    final_pose
                )

                contained = polygon.covers(footprint)

                full_metrics = validator.path_metrics(full)

                improved = (
                    full_metrics["total_steering_variation_deg"]
                    < before["total_steering_variation_deg"]
                    and full_metrics["max_steering_jump_deg"]
                    < before["max_steering_jump_deg"]
                    and full_metrics["total_curvature_variation"]
                    < before["total_curvature_variation"]
                    and full_metrics["max_curvature_jump"]
                    < before["max_curvature_jump"]
                )

                valid = (
                    parking_collision.is_valid
                    and full_collision.is_valid
                    and contained
                    and improved
                    and full.points[0].pose
                        == request.start_state.pose
                    and all(
                        p.direction
                        is validator.MovementDirection.FORWARD
                        for p in full.points[:-1]
                    )
                    and goal_pos <= 1e-6
                    and goal_yaw <= 1e-6
                )

                record.update({
                    "parking_collision":
                        validator.collision_details(
                            parking_collision
                        ),
                    "full_collision":
                        validator.collision_details(
                            full_collision
                        ),
                    "goal_position_error_m": goal_pos,
                    "goal_yaw_error_rad": goal_yaw,
                    "footprint_contained": contained,
                    "full_metrics": full_metrics,
                    "feasible": bool(valid),
                })

                print("Parking collision:", parking_collision)
                print("Full collision:", full_collision)
                print("Goal footprint:", contained)

                print(
                    "Total steering variation:",
                    full_metrics[
                        "total_steering_variation_deg"
                    ],
                )

                print(
                    "Max steering jump:",
                    full_metrics["max_steering_jump_deg"],
                )

                print("Feasible improved path:", bool(valid))

                if valid:
                    feasible.append((
                        full_metrics[
                            "total_steering_variation_deg"
                        ],
                        alpha,
                        parking,
                        full,
                    ))

            record["elapsed_sec"] = (
                time.monotonic() - case_started
            )

            records.append(record)

            (output / "trial_results.json").write_text(
                json.dumps(records, indent=2) + "\n"
            )

        print("\n===== FEASIBLE BLENDING SUMMARY =====")

        for record in records:
            print(
                f"alpha={record['alpha']:.2f} | "
                f"feasible={record['feasible']} | "
                f"steer TV="
                f"{record['metrics']['total_steering_variation_deg']:.3f}"
            )

        selected = None

        if feasible:
            tv, alpha, parking, full = min(
                feasible,
                key=lambda item: item[0],
            )

            parking_file = (
                output / "selected_parking_path.csv"
            )

            full_file = (
                output / "selected_full_path.csv"
            )

            validator.export_path(parking_file, parking)
            validator.export_path(full_file, full)

            selected = {
                "alpha": alpha,
                "metrics": validator.path_metrics(full),
                "parking_path": str(parking_file),
                "full_path": str(full_file),
                "parking_sha256":
                    validator.sha256(parking_file),
                "full_sha256":
                    validator.sha256(full_file),
            }

            print("\nSelected alpha:", alpha)
            print("Selected steering TV:", tv)
            print("B.5.3: FEASIBLE CANDIDATE FOUND")

        else:
            print("\nB.5.3: NO FEASIBLE IMPROVEMENT")
            print("Fallback: original baseline path")

        elapsed = time.monotonic() - started

        report = {
            "trials": records,
            "selected": selected,
            "elapsed_sec": elapsed,
            "online_budget_validated": False,
            "final_validation_pending": True,
        }

        (output / "blending_report.json").write_text(
            json.dumps(report, indent=2) + "\n"
        )

        print("Total elapsed:", elapsed)
        print("Evidence:", output)

    finally:
        if node is not None:
            node.destroy_node()

        validator.rclpy.shutdown()


if __name__ == "__main__":
    main()
