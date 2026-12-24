#!/usr/bin/env python3

"""Compare steering-aware Hybrid A* configurations on P03."""

import csv
import json
import math
import tempfile
import time

from pathlib import Path

import rclpy
from rclpy.parameter import Parameter

from avp_planning.nodes.mission_node import MissionNode

from avp_planning_core.models.geometry import Pose2D
from avp_planning_core.models.enums import ModuleStatus

from avp_planning_core.collision.continuous_collision_checker import (
    ContinuousCollisionChecker,
)

from avp_planning_core.planning.shared_planning_budget import (
    SharedPlanningBudget,
)

from avp_planning_core.parking_planner.analytic_hybrid_astar_planner import (
    AnalyticHybridAStarPlanner,
)

from avp_planning_core.parking_planner.steering_cost import (
    SteeringCostWeights,
)

from avp_planning_core.parking_planner.steering_aware_hybrid_astar_planner import (
    SteeringAwareHybridAStarPlanner,
)


ROOT = Path(__file__).resolve().parents[2]

BASELINE = (
    Path.home()
    / "avp_planning_evidence"
    / "geometry_guided_jt4vmx12"
)

OUTPUT_ROOT = (
    Path.home()
    / "avp_planning_evidence"
    / "path_smoothing"
)

CASES = [
    ("T0", False, 0.00, 0.00),
    ("T1", True,  0.00, 0.00),
    ("T2", True,  0.00, 0.05),
    ("T3", True,  0.05, 0.10),
    ("T4", True,  0.10, 0.25),
]


def calculate_metrics(path):
    points = path.points

    # Include the incoming straight road.
    # Exclude terminal stationary curvature reset.
    curvatures = [0.0] + [
        point.curvature
        for point in points[:-1]
    ]

    steering = [
        math.degrees(math.atan(2.79 * k))
        for k in curvatures
    ]

    curvature_changes = [
        abs(b - a)
        for a, b in zip(
            curvatures[:-1],
            curvatures[1:],
        )
    ]

    steering_changes = [
        abs(b - a)
        for a, b in zip(
            steering[:-1],
            steering[1:],
        )
    ]

    length = points[-1].accumulated_distance_m

    return {
        "point_count": len(points),
        "parking_length_m": length,
        "estimated_full_length_m": 6.0 + length,
        "max_abs_curvature": max(map(abs, curvatures)),
        "curvature_jump_count": sum(
            v > 1e-9 for v in curvature_changes
        ),
        "max_curvature_jump": max(
            curvature_changes, default=0.0
        ),
        "total_curvature_variation": sum(
            curvature_changes
        ),
        "max_steering_jump_deg": max(
            steering_changes, default=0.0
        ),
        "total_steering_variation_deg": sum(
            steering_changes
        ),
    }


def main():
    config_dir = (
        ROOT / "ros2_ws/src/avp_planning/config"
    )

    map_path = (
        ROOT / "simulation/maps/avp_parking_v1"
        / "avp_parking_v1.osm"
    )

    params = {
        "config_directory": str(config_dir),
        "vehicle_params_path": str(
            config_dir / "vehicle_params.yaml"
        ),
        "map_path": str(map_path),
        "scenario_path": str(
            map_path.parent / "scenarios/default.yaml"
        ),
    }

    with (BASELINE / "parking_path.csv").open() as f:
        first = next(csv.DictReader(f))

    transition = Pose2D(
        float(first["x"]),
        float(first["y"]),
        float(first["yaw"]),
    )

    OUTPUT_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    output = Path(
        tempfile.mkdtemp(
            prefix="b2_weight_benchmark_",
            dir=OUTPUT_ROOT,
        )
    )

    records = []

    rclpy.init()
    node = None

    try:
        node = MissionNode(
            parameter_overrides=[
                Parameter(key, value=value)
                for key, value in params.items()
            ]
        )

        for case_id, aware, ws, wc in CASES:

            print(
                f"\n===== {case_id} =====",
                flush=True,
            )

            print("State key:", "4D" if aware else "3D")
            print("Steering weight:", ws)
            print("Steering change weight:", wc)

            started = time.monotonic()

            request = node.create_planning_request()
            configuration = request.configuration
            goal = request.resolved_mission.goal_pose

            budget = SharedPlanningBudget.from_configuration(
                configuration,
                request_started_monotonic=started,
            )

            checker = ContinuousCollisionChecker(request)

            if aware:
                planner = SteeringAwareHybridAStarPlanner(
                    checker,
                    weights=SteeringCostWeights(ws, wc),
                    initial_steering_rad=0.0,
                )
            else:
                planner = AnalyticHybridAStarPlanner(
                    checker
                )

            search_started = time.monotonic()

            report = planner.plan_detailed(
                transition,
                goal,
                configuration.constraints,
                configuration.hybrid_astar,
                budget,
            )

            elapsed = time.monotonic() - search_started
            result = report.result

            record = {
                "case": case_id,
                "state_key": "4D" if aware else "3D",
                "steering_weight": ws,
                "steering_change_weight_m": wc,
                "status": result.status.name,
                "expanded_states": result.expanded_states,
                "elapsed_sec": elapsed,
                "reason": result.reason,
                "solution_kind": report.solution_kind,
                "analytic_source": report.analytic_source,
                "analytic_word": report.analytic_word,
                "prefix_length_m": report.prefix_length_m,
                "metrics": None,
                "collision_result": None,
                "new_path_certified": False,
            }

            print("Status:", result.status.name)
            print("Expanded states:", result.expanded_states)
            print("Elapsed:", elapsed)
            print("Reason:", result.reason)

            if (
                result.status is ModuleStatus.SUCCESS
                and result.path is not None
            ):
                path = result.path

                collision = checker.check_path(path)

                record["collision_result"] = str(collision)

                metrics = calculate_metrics(path)

                record["metrics"] = metrics

                print("Collision result:", collision)
                print("Solution kind:", report.solution_kind)
                print("Analytic word:", report.analytic_word)
                print("Prefix length:", report.prefix_length_m)

                for key, value in metrics.items():
                    print(f"{key}: {value}")

            records.append(record)

            # Save partial results after every completed case.
            (output / "benchmark_report.json").write_text(
                json.dumps(
                    records,
                    indent=2,
                    default=str,
                ) + "\n"
            )

        print("\n===== BENCHMARK SUMMARY =====")

        print(
            f"{'Case':<6}"
            f"{'State':<7}"
            f"{'ws':>7}"
            f"{'wc':>7}"
            f"{'Status':>14}"
            f"{'States':>9}"
            f"{'Time(s)':>10}"
            f"{'Steer TV':>12}"
        )

        for row in records:
            metrics = row["metrics"]

            tv = (
                f"{metrics['total_steering_variation_deg']:.3f}"
                if metrics is not None
                else "N/A"
            )

            print(
                f"{row['case']:<6}"
                f"{row['state_key']:<7}"
                f"{row['steering_weight']:>7.2f}"
                f"{row['steering_change_weight_m']:>7.2f}"
                f"{row['status']:>14}"
                f"{row['expanded_states']:>9}"
                f"{row['elapsed_sec']:>10.3f}"
                f"{tv:>12}"
            )

        print("\nEvidence:", output)
        print("B.2 WEIGHT BENCHMARK: FINISHED")

    finally:
        if node is not None:
            node.destroy_node()

        rclpy.shutdown()


if __name__ == "__main__":
    main()
