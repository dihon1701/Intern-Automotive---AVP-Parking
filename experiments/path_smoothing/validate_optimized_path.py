#!/usr/bin/env python3

"""Validate the optimized P03 path using existing AVP modules."""

import csv
import json
import math
import hashlib
import tempfile
import time

from pathlib import Path
from dataclasses import asdict

import rclpy
from rclpy.parameter import Parameter

from avp_planning.nodes.mission_node import MissionNode

from avp_planning_core.models.geometry import Pose2D

from avp_planning_core.models.enums import (
    MovementDirection,
)

from avp_planning_core.models.path import (
    PathPoint,
    PlanningPath,
)

from avp_planning_core.parking_planner.analytic_hybrid_astar_planner import (
    merge_forward_paths,
)

from avp_planning_core.collision.continuous_collision_checker import (
    ContinuousCollisionChecker,
)

from avp_planning_core.collision.collision_geometry import (
    CollisionGeometry,
    polygon_to_shapely,
)


ROOT = Path(__file__).resolve().parents[2]

EVIDENCE = Path.home() / "avp_planning_evidence"

BASELINE = EVIDENCE / "geometry_guided_jt4vmx12"

CANDIDATE = (
    EVIDENCE
    / "path_smoothing"
    / "b5_arc_optimizer_knmue6y6"
    / "candidate_parking_path.csv"
)

OUTPUT_ROOT = EVIDENCE / "path_smoothing"

EXPECTED_ROAD_SHA = (
    "eec61c3776b9d3d1c79469d3e223014dcd44f6ea1147c8fe7ed5b5d795167750"
)

EXPECTED_CONFIG_SHA = (
    "7ca6a6a5b3319a6a5f77c799d00b5bbd00d3701cbf05edb294f7bb8623eba94e1d"
)

# Exact E0 configuration fingerprint.
EXPECTED_CONFIG_SHA = (
    "7ca6a6a5b3319a6a5f77c799d00b5bbd00d3701cbf05edb294f7bb8623eba94e1d"
).replace(
    "3319a6a5f77",
    "3319a6a5b"
)

EXPECTED_CONFIG_SHA = (
    "7ca6a6a5b3319a6a5f77c799d00b5bbd00d3701cbf05edb294f7bb8623eba94e1d"
)

# Use the actual fingerprint recorded by E0.
EXPECTED_CONFIG_SHA = (
    "7ca6a6a5b3319a6f57c799d00b5bbd00d3701cbf05edb294f7bb8623eba94e1d"
)

EXPECTED_MAP_SHA = (
    "0c4136f70b76b74298aa9ff99ece7c126b84361da3982c55d39ab3652497f567"
)

EXPECTED_SCENARIO_SHA = (
    "3552e45f91bb35a1853173fd1319a68786707cef26125240247c311ac06eb4af"
)

BASELINE_LENGTH = 17.19780987184582
BASELINE_STEER_TV = 481.28454790989144
BASELINE_STEER_JUMP = 80.21409131831524
BASELINE_CURVATURE_TV = 3.5825194174748107
BASELINE_CURVATURE_JUMP = 0.6037909537369744

WHEELBASE = 2.79
MAX_CURVATURE = math.tan(0.70) / WHEELBASE


def sha256(path):
    return hashlib.sha256(
        path.read_bytes()
    ).hexdigest()


def load_path(filename):
    points = []

    with filename.open(newline="") as f:
        for row in csv.DictReader(f):

            point = PathPoint(
                pose=Pose2D(
                    float(row["x"]),
                    float(row["y"]),
                    float(row["yaw"]),
                ),
                direction=MovementDirection[
                    row["direction"]
                ],
                curvature=float(row["curvature"]),
                accumulated_distance_m=float(
                    row["accumulated_distance_m"]
                ),
            )

            points.append(point)

    if len(points) < 2:
        raise ValueError("Path contains too few points")

    return PlanningPath(
        points=tuple(points)
    )


def export_path(filename, path):
    with filename.open("x", newline="") as f:
        writer = csv.writer(f)

        writer.writerow([
            "x",
            "y",
            "yaw",
            "direction",
            "curvature",
            "accumulated_distance_m",
        ])

        for point in path.points:
            writer.writerow([
                point.pose.x,
                point.pose.y,
                point.pose.yaw,
                point.direction.name,
                point.curvature,
                point.accumulated_distance_m,
            ])


def pose_error(actual, expected):
    position = math.hypot(
        actual.x - expected.x,
        actual.y - expected.y,
    )

    yaw = abs(math.remainder(
        actual.yaw - expected.yaw,
        math.tau,
    ))

    return position, yaw


def collision_details(result):
    return {
        "is_valid": result.is_valid,
        "obstacle_ids": list(result.obstacle_ids),
        "outside_drivable_region":
            result.outside_drivable_region,
        "first_invalid_pose": (
            asdict(result.first_invalid_pose)
            if result.first_invalid_pose is not None
            else None
        ),
    }


def path_metrics(path):
    k = [
        point.curvature
        for point in path.points[:-1]
    ]

    steering = [
        math.degrees(
            math.atan(WHEELBASE * value)
        )
        for value in k
    ]

    dk = [
        abs(b - a)
        for a, b in zip(k[:-1], k[1:])
    ]

    dd = [
        abs(b - a)
        for a, b in zip(
            steering[:-1],
            steering[1:],
        )
    ]

    return {
        "point_count": len(path.points),
        "length_m": path.length_m,
        "max_abs_curvature": max(map(abs, k)),
        "max_curvature_jump": max(dk, default=0.0),
        "total_curvature_variation": sum(dk),
        "max_steering_jump_deg": max(dd, default=0.0),
        "total_steering_variation_deg": sum(dd),
    }


def main():
    OUTPUT_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    output = Path(tempfile.mkdtemp(
        prefix="b6_optimized_validation_",
        dir=OUTPUT_ROOT,
    ))

    report = {
        "status": "NOT_VALIDATED",
        "candidate": str(CANDIDATE),
        "checks": {},
        "certified": False,
        "scope": "Offline P03 static mission validation",
    }

    def check(name, condition):
        condition = bool(condition)
        report["checks"][name] = condition

        print(
            f"{name}: "
            f"{'PASS' if condition else 'FAIL'}"
        )

        return condition

    config_dir = (
        ROOT / "ros2_ws/src/avp_planning/config"
    )

    map_path = (
        ROOT / "simulation/maps/avp_parking_v1"
        / "avp_parking_v1.osm"
    )

    scenario_path = (
        map_path.parent / "scenarios/default.yaml"
    )

    params = {
        "config_directory": str(config_dir),
        "vehicle_params_path": str(
            config_dir / "vehicle_params.yaml"
        ),
        "map_path": str(map_path),
        "scenario_path": str(scenario_path),
    }

    node = None
    initialized = False
    started = time.monotonic()

    try:
        print("===== REQUEST AND PATH LOADING =====")

        road_file = BASELINE / "road_path.csv"

        report["input_hashes"] = {
            "road": sha256(road_file),
            "candidate": sha256(CANDIDATE),
            "map": sha256(map_path),
            "scenario": sha256(scenario_path),
        }

        check(
            "Road identity",
            report["input_hashes"]["road"]
            == EXPECTED_ROAD_SHA,
        )

        check(
            "Map identity",
            report["input_hashes"]["map"]
            == EXPECTED_MAP_SHA,
        )

        check(
            "Scenario identity",
            report["input_hashes"]["scenario"]
            == EXPECTED_SCENARIO_SHA,
        )

        rclpy.init()
        initialized = True

        node = MissionNode(
            parameter_overrides=[
                Parameter(key, value=value)
                for key, value in params.items()
            ]
        )

        request = node.create_planning_request()
        configuration = request.configuration

        check(
            "Configuration identity",
            request.context.config_sha256
            == EXPECTED_CONFIG_SHA,
        )

        check(
            "Target authorization",
            request.resolved_mission.allowed_parking_ids
            == ("P03",),
        )

        check(
            "Forward-only policy",
            configuration.constraints.motion_policy.name
            == "FORWARD_ONLY",
        )

        if not all(report["checks"].values()):
            raise RuntimeError("Request identity mismatch")

        checker = ContinuousCollisionChecker(request)

        road = load_path(road_file)
        parking = load_path(CANDIDATE)

        print("Road points:", len(road.points))
        print("Parking points:", len(parking.points))
        print("Road length:", road.length_m)
        print("Parking length:", parking.length_m)

        print("\n===== B.5.2 PARKING COLLISION =====")

        parking_collision = checker.check_path(parking)

        report["parking_collision"] = collision_details(
            parking_collision
        )

        print(parking_collision)

        check(
            "Parking continuous collision",
            parking_collision.is_valid,
        )

        print("\n===== B.6 PATH INTEGRATION =====")

        seam_valid = check(
            "Exact road-parking seam",
            road.points[-1].pose
            == parking.points[0].pose,
        )

        if not seam_valid:
            raise RuntimeError("Road-parking seam mismatch")

        full = merge_forward_paths(road, parking)

        check(
            "Full point count",
            len(full.points)
            == len(road.points) + len(parking.points) - 1,
        )

        check(
            "Start pose",
            full.points[0].pose
            == request.start_state.pose,
        )

        check(
            "Forward motion",
            all(
                p.direction is MovementDirection.FORWARD
                for p in full.points[:-1]
            ),
        )

        check(
            "Stationary terminal",
            full.points[-1].direction
            is MovementDirection.STATIONARY
            and full.points[-1].curvature == 0.0,
        )

        check(
            "Strictly increasing distance",
            all(
                b.accumulated_distance_m
                > a.accumulated_distance_m
                for a, b in zip(
                    full.points[:-1],
                    full.points[1:],
                )
            ),
        )

        check(
            "Integrated length",
            abs(
                full.length_m
                - road.length_m
                - parking.length_m
            ) <= 1e-9,
        )

        print("Full points:", len(full.points))
        print("Full length:", full.length_m)

        print("\n===== FULL PATH COLLISION =====")

        full_collision = checker.check_path(full)

        report["full_collision"] = collision_details(
            full_collision
        )

        print(full_collision)

        check(
            "Full continuous collision",
            full_collision.is_valid,
        )

        print("\n===== FINAL GOAL VALIDATION =====")

        final_pose = full.points[-1].pose
        goal = request.resolved_mission.goal_pose

        position_error, yaw_error = pose_error(
            final_pose, goal
        )

        report["goal_errors"] = {
            "position_m": position_error,
            "yaw_rad": yaw_error,
            "yaw_deg": math.degrees(yaw_error),
        }

        print("Position error:", position_error)
        print("Yaw error rad:", yaw_error)

        check(
            "Goal position tolerance",
            position_error
            <= configuration.constraints.goal_position_tolerance_m,
        )

        check(
            "Goal yaw tolerance",
            yaw_error
            <= configuration.constraints.goal_yaw_tolerance_rad,
        )

        print("\n===== FINAL PARKING FOOTPRINT =====")

        area = next(
            area
            for area in request.map_context.parking_areas
            if area.parking_id == "P03"
        )

        geometry = CollisionGeometry(request)

        polygon = polygon_to_shapely(
            area.boundary
        )

        footprint = geometry.footprint_polygon(
            final_pose
        )

        contained = polygon.covers(footprint)

        report["parking_containment"] = {
            "parking_id": "P03",
            "contained": contained,
            "footprint_area_m2": footprint.area,
            "outside_area_m2":
                footprint.difference(polygon).area,
            "boundary_clearance_m": (
                polygon.boundary.distance(footprint)
                if contained else None
            ),
        }

        print(report["parking_containment"])

        check(
            "Final safety footprint inside P03",
            contained,
        )

        print("\n===== PATH QUALITY VALIDATION =====")

        metrics = path_metrics(full)

        report["metrics"] = metrics

        for key, value in metrics.items():
            print(f"{key}: {value}")

        check(
            "Curvature limit",
            metrics["max_abs_curvature"]
            <= MAX_CURVATURE + 1e-9,
        )

        check(
            "Full length target",
            full.length_m
            <= BASELINE_LENGTH * 1.10 + 1e-8,
        )

        targets = {
            "max_curvature_jump":
                BASELINE_CURVATURE_JUMP * 0.5,
            "total_curvature_variation":
                BASELINE_CURVATURE_TV * 0.5,
            "max_steering_jump_deg":
                BASELINE_STEER_JUMP * 0.5,
            "total_steering_variation_deg":
                BASELINE_STEER_TV * 0.5,
        }

        report["quality_targets"] = {}

        for name, target in targets.items():
            achieved = metrics[name] <= target

            report["quality_targets"][name] = {
                "actual": metrics[name],
                "target": target,
                "achieved": achieved,
            }

            print(
                f"{name} target: "
                f"{'PASS' if achieved else 'FAIL'}"
            )

        print("\n===== VALIDATION SUMMARY =====")

        valid = all(report["checks"].values())

        passed = sum(report["checks"].values())
        total = len(report["checks"])

        print(f"Mandatory checks: {passed}/{total}")

        if valid:
            paths = {
                "road_path.csv": road,
                "optimized_parking_path.csv": parking,
                "optimized_full_path.csv": full,
            }

            report["exported_paths"] = {}

            for filename, path in paths.items():
                destination = output / filename

                export_path(destination, path)

                report["exported_paths"][filename] = {
                    "sha256": sha256(destination),
                    "point_count": len(path.points),
                    "length_m": path.length_m,
                }

            report["status"] = (
                "OPTIMIZED_P03_STATIC_VALIDATION_PASS"
            )

            report["certified"] = True

        else:
            report["status"] = (
                "OPTIMIZED_P03_VALIDATION_FAILED"
            )

        print("Status:", report["status"])
        print("Certified:", report["certified"])

    except Exception as exc:
        report["status"] = "VALIDATION_ERROR"
        report["error"] = repr(exc)
        report["certified"] = False
        raise

    finally:
        report["validation_wall_time_sec"] = (
            time.monotonic() - started
        )

        report["online_planning_budget_validated"] = False

        (output / "validation_report.json").write_text(
            json.dumps(report, indent=2) + "\n"
        )

        print(
            "Validation wall time:",
            report["validation_wall_time_sec"],
        )

        print("Evidence:", output)

        if node is not None:
            node.destroy_node()

        if initialized:
            rclpy.shutdown()


if __name__ == "__main__":
    main()
