#!/usr/bin/env python3
"""Reproduce the historical P03 forward path without core changes."""

import csv
import hashlib
import json
import math
import tempfile
import time
import traceback

from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.parameter import Parameter

from avp_planning.nodes.mission_node import MissionNode

from avp_planning_core.models.enums import (
    ModuleStatus,
    MovementDirection,
)

from avp_planning_core.global_planner.lanelet_global_route_planner import (
    LaneletGlobalRoutePlanner,
)

from avp_planning_core.global_planner.reference_road_path_planner import (
    ReferenceRoadPathPlanner,
)

from avp_planning_core.parking_planner.lanelet_transition_generator import (
    LaneletTransitionGenerator,
)

from avp_planning_core.parking_planner.analytic_hybrid_astar_planner import (
    AnalyticHybridAStarPlanner,
    merge_forward_paths,
)

from avp_planning_core.collision.continuous_collision_checker import (
    ContinuousCollisionChecker,
)

from avp_planning_core.collision.collision_geometry import (
    CollisionGeometry,
    polygon_to_shapely,
)

from avp_planning_core.planning.shared_planning_budget import (
    SharedPlanningBudget,
)


ROOT = Path.home() / "Automated-Valet-Parking"

EVIDENCE = Path.home() / "avp_planning_evidence"

BASELINE = EVIDENCE / "geometry_guided_jt4vmx12"

CHECKPOINT = BASELINE / "geometry_guided_verified.json"

CHECKPOINT_SHA = (
    "101f6d78a03482e272fa072a2b968bebfe97e6af7ac6c1a1ec2c6331bf65ff04"
)

EXPECTED_CSV = {
    "road_path.csv":
        "eec61c3776b9d3d1c79469d3e223014dcd44f6ea1147c8fe7ed5b5d795167750",
    "parking_path.csv":
        "aad0cc47853e1dc8a87226ef08e9ae56cf63687a61eb239f5cff86d590837162",
    "full_path.csv":
        "af8ff9de60c9394436a383641cb66d74bd61d0e1275c6caec4f5a85c56270321",
}

EXPECTED_MAP_SHA = (
    "0c4136f70b76b74298aa9ff99ece7c126b84361da3982c55d39ab3652497f567"
)

EXPECTED_SCENARIO_SHA = (
    "3552e45f91bb35a1853173fd1319a68786707cef26125240247c311ac06eb4af"
)

EXPECTED_CONFIG_SHA = (
    "7ca6a6a5b3319a6f57c799d00b5bbd00d3701cbf05edb294f7bb8623eba94e1d"
)

COLUMNS = [
    "x",
    "y",
    "yaw",
    "direction",
    "curvature",
    "accumulated_distance_m",
]

POSE_TOL = 1e-6
CURVATURE_TOL = 1e-9
DISTANCE_TOL = 1e-9


def sha256(path):
    return hashlib.sha256(
        Path(path).read_bytes()
    ).hexdigest()


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def pose_dict(pose):
    return {
        "x": pose.x,
        "y": pose.y,
        "yaw": pose.yaw,
    }


def pose_error(a, b):
    return (
        math.hypot(a.x - b.x, a.y - b.y),
        abs(math.remainder(a.yaw - b.yaw, math.tau)),
    )


def verify_baseline():

    require(
        sha256(CHECKPOINT) == CHECKPOINT_SHA,
        "Historical checkpoint hash mismatch",
    )

    data = json.loads(CHECKPOINT.read_text())

    fingerprints = data["preserved_fingerprints"]

    require(
        len(fingerprints) == 59,
        "Expected 59 protected fingerprints",
    )

    for filename, expected in fingerprints.items():

        require(
            sha256(Path(filename)) == expected,
            f"Protected fingerprint mismatch: {filename}",
        )

    for filename, expected in EXPECTED_CSV.items():

        require(
            sha256(BASELINE / filename) == expected,
            f"Historical CSV mismatch: {filename}",
        )

    require(
        data["p03_status"]
        == "CERTIFIED_FORWARD_MISSION_PATH",
        "Historical certification status mismatch",
    )

    require(
        data["selected"]["continuous_full_path_certified"],
        "Historical full path not certified",
    )

    require(
        data["selected"]["parking_footprint_contained"],
        "Historical parking containment missing",
    )

    return {
        "checkpoint": "MATCH",
        "protected_fingerprints": 59,
        "historical_csv": 3,
    }


def write_path(path, filename):

    with filename.open("x", newline="") as f:

        writer = csv.writer(f)

        writer.writerow(COLUMNS)

        for p in path.points:

            writer.writerow([
                p.pose.x,
                p.pose.y,
                p.pose.yaw,
                p.direction.name,
                p.curvature,
                p.accumulated_distance_m,
            ])


def read_rows(filename):

    with filename.open(newline="") as f:

        reader = csv.DictReader(f)

        require(
            reader.fieldnames == COLUMNS,
            f"CSV schema mismatch: {filename}",
        )

        return list(reader)


def compare_csv(historical, reproduced):

    old = read_rows(historical)
    new = read_rows(reproduced)

    same_count = len(old) == len(new)

    max_error = {
        "position_m": 0.0,
        "yaw_rad": 0.0,
        "curvature": 0.0,
        "distance_m": 0.0,
    }

    direction_mismatches = 0
    numeric_mismatches = 0

    for a, b in zip(old, new):

        position = math.hypot(
            float(a["x"]) - float(b["x"]),
            float(a["y"]) - float(b["y"]),
        )

        yaw = abs(math.remainder(
            float(a["yaw"]) - float(b["yaw"]),
            math.tau,
        ))

        curvature = abs(
            float(a["curvature"])
            - float(b["curvature"])
        )

        distance = abs(
            float(a["accumulated_distance_m"])
            - float(b["accumulated_distance_m"])
        )

        max_error["position_m"] = max(
            max_error["position_m"], position
        )

        max_error["yaw_rad"] = max(
            max_error["yaw_rad"], yaw
        )

        max_error["curvature"] = max(
            max_error["curvature"], curvature
        )

        max_error["distance_m"] = max(
            max_error["distance_m"], distance
        )

        if a["direction"] != b["direction"]:
            direction_mismatches += 1

        if any(
            float(a[key]) != float(b[key])
            for key in COLUMNS
            if key != "direction"
        ):
            numeric_mismatches += 1

    tolerance_match = (
        same_count
        and direction_mismatches == 0
        and max_error["position_m"] <= POSE_TOL
        and max_error["yaw_rad"] <= POSE_TOL
        and max_error["curvature"] <= CURVATURE_TOL
        and max_error["distance_m"] <= DISTANCE_TOL
    )

    exact_numeric_match = (
        same_count
        and direction_mismatches == 0
        and numeric_mismatches == 0
    )

    return {
        "historical_points": len(old),
        "reproduced_points": len(new),
        "direction_mismatches": direction_mismatches,
        "numeric_mismatch_rows": numeric_mismatches,
        "maximum_errors": max_error,
        "tolerance_match": tolerance_match,
        "exact_numeric_match": exact_numeric_match,
        "historical_sha256": sha256(historical),
        "reproduced_sha256": sha256(reproduced),
        "sha256_match": (
            sha256(historical) == sha256(reproduced)
        ),
    }


def quality_metrics(path, wheelbase):

    points = path.points

    curvatures = [
        p.curvature for p in points[:-1]
    ]

    steering = [
        math.atan(wheelbase * k)
        for k in curvatures
    ]

    dk = [
        b - a
        for a, b in zip(curvatures, curvatures[1:])
    ]

    dd = [
        b - a
        for a, b in zip(steering, steering[1:])
    ]

    return {
        "points": len(points),
        "length_m": path.length_m,
        "max_abs_curvature": max(
            map(abs, curvatures), default=0.0
        ),
        "moving_curvature_jumps": sum(
            abs(v) > CURVATURE_TOL for v in dk
        ),
        "max_curvature_jump": max(
            map(abs, dk), default=0.0
        ),
        "total_curvature_variation": sum(map(abs, dk)),
        "max_steering_jump_deg": math.degrees(
            max(map(abs, dd), default=0.0)
        ),
        "total_steering_variation_deg": math.degrees(
            sum(map(abs, dd))
        ),
    }


def main():

    out = Path(tempfile.mkdtemp(
        prefix="path_quality_e0_",
        dir=EVIDENCE,
    ))

    report = {
        "experiment": "P03_REPRODUCIBLE_BASELINE_E0",
        "created_at_utc": datetime.now(
            timezone.utc
        ).isoformat(),
        "status": "INCOMPLETE",
        "transition_policy": "FIXED_HISTORICAL",
        "configuration_overridden": False,
        "production_modified": False,
        "smoothing_executed": False,
        "publication_executed": False,
        "checks": {},
        "script_sha256": sha256(Path(__file__)),
    }

    checks = report["checks"]

    node = None
    initialized = False
    error = None

    def passed(identifier, condition, description):

        checks[identifier] = {
            "passed": bool(condition),
            "description": description,
        }

        print(
            identifier,
            "PASS" if condition else "FAIL",
            description,
        )

        require(condition, description)

    try:

        print("===== BASELINE INTEGRITY BEFORE =====")

        report["integrity_before"] = verify_baseline()

        passed(
            "E0-C01",
            True,
            "59 protected fingerprints verified",
        )

        passed(
            "E0-C02",
            True,
            "3 historical CSV hashes verified",
        )

        config_dir = ROOT / "ros2_ws/src/avp_planning/config"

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

        rclpy.init()
        initialized = True

        node = MissionNode(
            parameter_overrides=[
                Parameter(key, value=value)
                for key, value in params.items()
            ]
        )

        started = time.monotonic()

        request = node.create_planning_request()

        repository = node._repository

        configuration = request.configuration

        goal = request.resolved_mission.goal_pose
        start = request.start_state.pose

        print("\n===== REQUEST IDENTITY =====")

        identity = {
            "map_sha256":
                request.map_context.metadata.map_sha256,
            "scenario_sha256":
                request.map_context.scenario_sha256,
            "start_pose": pose_dict(start),
            "start_speed_mps": request.start_state.speed_mps,
            "goal_pose": pose_dict(goal),
            "allowed_parking_ids":
                request.resolved_mission.allowed_parking_ids,
            "approach_lanelet_ids":
                request.resolved_mission.approach_lanelet_ids,
        }

        # Read the validated RequestContext fingerprint.
        config_sha = request.context.config_sha256

        identity["config_sha256"] = config_sha

        report["request_identity"] = identity

        print(json.dumps(identity, indent=2))

        passed(
            "E0-C03",
            identity["map_sha256"] == EXPECTED_MAP_SHA
            and identity["scenario_sha256"]
                == EXPECTED_SCENARIO_SHA
            and config_sha == EXPECTED_CONFIG_SHA
            and (start.x, start.y, start.yaw)
                == (4.0, 8.0, 0.0)
            and request.start_state.speed_mps == 0.0
            and (goal.x, goal.y, goal.yaw) == (
                15.500000107069697,
                15.655000431494424,
                1.5707963268002672,
            )
            and request.resolved_mission.allowed_parking_ids
                == ("P03",)
            and request.resolved_mission.approach_lanelet_ids
                == (102, 103, 203, 204)
            and configuration.constraints.motion_policy.name
                == "FORWARD_ONLY",
            "Historical request identity",
        )

        budget = SharedPlanningBudget.from_configuration(
            configuration,
            request_started_monotonic=started,
        )

        checker = ContinuousCollisionChecker(request)

        print("\n===== GLOBAL ROUTE =====")

        global_result = LaneletGlobalRoutePlanner(
            sampling_interval_m=0.25
        ).plan_candidates(
            request, repository, budget
        )

        require(
            global_result.status is ModuleStatus.SUCCESS,
            global_result.reason,
        )

        routes = [
            c for c in global_result.candidates
            if c.reference_path.lanelet_ids == (101, 102)
        ]

        require(
            len(routes) == 1,
            "Historical route not uniquely recovered",
        )

        reference = routes[0].reference_path

        transitions = LaneletTransitionGenerator(
            repository,
            sampling_interval_m=0.5,
        ).generate(
            request, reference, checker, budget
        )

        selected = [
            c for c in transitions
            if c.candidate_id == "101-102:12"
        ]

        require(
            len(selected) == 1,
            "Historical transition not uniquely recovered",
        )

        transition = selected[0]

        passed(
            "E0-C04",
            transition.lanelet_id == 102
            and math.hypot(
                transition.pose.x - 10.0,
                transition.pose.y - 8.000000203025976,
            ) <= POSE_TOL
            and abs(math.remainder(
                transition.pose.yaw
                - 2.176037009045435e-12,
                math.tau,
            )) <= POSE_TOL,
            "Historical transition recovered",
        )

        report["transition"] = {
            "candidate_id": transition.candidate_id,
            "lanelet_id": transition.lanelet_id,
            "pose": pose_dict(transition.pose),
            "route_distance_m": transition.route_distance_m,
        }

        print("\n===== ROAD PATH =====")

        road = ReferenceRoadPathPlanner().plan(
            request, reference, transition, budget
        )

        require(
            road.status is ModuleStatus.SUCCESS,
            road.reason,
        )

        passed(
            "E0-C05",
            checker.check_path(road.path).is_valid,
            "Road continuous collision check",
        )

        print("\n===== PARKING SEARCH =====")

        detailed = AnalyticHybridAStarPlanner(
            checker
        ).plan_detailed(
            transition.pose,
            goal,
            configuration.constraints,
            configuration.hybrid_astar,
            budget,
        )

        parking = detailed.result

        report["parking_search"] = {
            "status": parking.status.name,
            "reason": parking.reason,
            "expanded_states": parking.expanded_states,
            "elapsed_sec": parking.elapsed_sec,
            "solution_kind": detailed.solution_kind,
            "analytic_source": detailed.analytic_source,
            "analytic_word": detailed.analytic_word,
            "prefix_length_m": detailed.prefix_length_m,
            "shot_start": (
                pose_dict(detailed.shot_start)
                if detailed.shot_start is not None
                else None
            ),
        }

        print(json.dumps(
            report["parking_search"], indent=2
        ))

        require(
            parking.status is ModuleStatus.SUCCESS,
            f"Parking search: {parking.status.name}: "
            f"{parking.reason}",
        )

        passed(
            "E0-C06",
            checker.check_path(parking.path).is_valid,
            "Parking continuous collision check",
        )

        print("\n===== PATH INTEGRATION =====")

        full = merge_forward_paths(
            road.path, parking.path
        )

        expected_count = (
            len(road.path.points)
            + len(parking.path.points)
            - 1
        )

        seam_index = len(road.path.points) - 1

        seam = full.points[seam_index]

        passed(
            "E0-C07",
            len(full.points) == expected_count
            and seam.pose == parking.path.points[0].pose
            and seam.curvature
                == parking.path.points[0].curvature
            and seam.direction is MovementDirection.FORWARD
            and full.points[0].pose == start
            and full.points[-1].direction
                is MovementDirection.STATIONARY
            and all(
                p.direction is MovementDirection.FORWARD
                for p in full.points[:-1]
            )
            and all(
                b.accumulated_distance_m
                > a.accumulated_distance_m
                for a, b in zip(
                    full.points, full.points[1:]
                )
            )
            and abs(
                full.length_m
                - road.path.length_m
                - parking.path.length_m
            ) <= DISTANCE_TOL,
            "Full path integration and seam structure",
        )

        print("\n===== FULL PATH COLLISION =====")

        collision = checker.check_path(full)

        report["full_path_collision"] = {
            "is_valid": collision.is_valid,
            "obstacle_ids": collision.obstacle_ids,
            "outside_drivable_region":
                collision.outside_drivable_region,
        }

        passed(
            "E0-C08",
            collision.is_valid,
            "Full path continuous collision check",
        )

        final_pose = full.points[-1].pose

        position_error, yaw_error = pose_error(
            final_pose, goal
        )

        report["goal_errors"] = {
            "position_m": position_error,
            "yaw_rad": yaw_error,
            "yaw_deg": math.degrees(yaw_error),
        }

        passed(
            "E0-C09",
            position_error
                <= configuration.constraints.goal_position_tolerance_m
            and yaw_error
                <= configuration.constraints.goal_yaw_tolerance_rad,
            "Goal position and yaw tolerance",
        )

        print("\n===== PARKING CONTAINMENT =====")

        area = next(
            area
            for area in request.map_context.parking_areas
            if area.parking_id == "P03"
        )

        geometry = CollisionGeometry(request)

        polygon = polygon_to_shapely(area.boundary)

        footprint = geometry.footprint_polygon(
            final_pose
        )

        contained = polygon.covers(footprint)

        report["parking_containment"] = {
            "parking_id": "P03",
            "safety_footprint_contained": contained,
            "safety_footprint_area_m2": footprint.area,
            "outside_area_m2":
                footprint.difference(polygon).area,
            "boundary_clearance_m": (
                polygon.boundary.distance(footprint)
                if contained else None
            ),
        }

        passed(
            "E0-C10",
            contained,
            "Final safety footprint contained in P03",
        )

        report["budget"] = {
            "elapsed_sec": time.monotonic() - started,
            "remaining_time_sec":
                budget.remaining_time_sec(),
            "remaining_iterations":
                budget.remaining_iterations(),
            "exhausted": budget.is_exhausted(),
            "cancelled": budget.is_cancelled(),
        }

        passed(
            "E0-C11",
            not report["budget"]["exhausted"]
            and not report["budget"]["cancelled"]
            and report["budget"]["remaining_time_sec"] > 0,
            "Shared budget respected through final validation",
        )

        print("\n===== EXPORT AND COMPARISON =====")

        paths = {
            "road_path.csv": road.path,
            "parking_path.csv": parking.path,
            "full_path.csv": full,
        }

        report["quality_metrics"] = {}
        report["comparison"] = {}

        for filename, path in paths.items():

            destination = out / filename

            write_path(path, destination)

            report["quality_metrics"][filename] = (
                quality_metrics(
                    path,
                    configuration.vehicle_params.wheel_base,
                )
            )

            comparison = compare_csv(
                BASELINE / filename,
                destination,
            )

            report["comparison"][filename] = comparison

            print(
                filename,
                "points:", len(path.points),
                "length:", path.length_m,
                "numeric_match:",
                    comparison["exact_numeric_match"],
                "sha256_match:",
                    comparison["sha256_match"],
            )

        passed(
            "E0-C12",
            all((out / name).is_file() for name in paths)
            and detailed.solution_kind is not None,
            "Path CSVs and solution provenance collected",
        )

        passed(
            "E0-C13",
            all(
                c["tolerance_match"]
                for c in report["comparison"].values()
            ),
            "All three paths match historical numeric tolerances",
        )

    except Exception as exc:

        error = str(exc)

        report["error"] = error

        traceback.print_exc()

    finally:

        print("\n===== BASELINE INTEGRITY AFTER =====")

        try:

            report["integrity_after"] = verify_baseline()

            print("Historical integrity: PASS")

        except Exception as exc:

            error = f"Final integrity failure: {exc}"

            report["integrity_after"] = {
                "error": str(exc)
            }

        if node is not None:
            node.destroy_node()

        if initialized:
            rclpy.try_shutdown()

        count = sum(
            item["passed"] for item in checks.values()
        )

        report["passed_checks"] = count
        report["expected_checks"] = 13

        if error is None and count == 13:

            report["status"] = (
                "E0_REPRODUCED_PENDING_REVIEW"
            )

        else:

            report["status"] = "E0_FAILED_OR_INCOMPLETE"
            report["error"] = error

        destination = out / "baseline_e0_report.json"

        with destination.open("x") as f:

            json.dump(
                report, f, indent=2, allow_nan=False
            )

            f.write("\n")

        print("\n===== FINAL SUMMARY =====")

        print("Status:", report["status"])
        print("Acceptance checks:", f"{count}/13")
        print("Evidence:", out)
        print("Report SHA256:", sha256(destination))
        print("PRODUCTION MODIFIED: NO")
        print("SMOOTHING EXECUTED: NO")
        print("ROS PATH PUBLICATION: NO")

    return 0 if report["status"] == (
        "E0_REPRODUCED_PENDING_REVIEW"
    ) else 1


if __name__ == "__main__":
    raise SystemExit(main())
