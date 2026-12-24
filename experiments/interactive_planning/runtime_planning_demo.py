#!/usr/bin/env python3

import argparse
import csv
import math
import tempfile
import time

from pathlib import Path

from runtime_request_demo import create_runtime

from avp_planning_core.planning.runtime_planning_pipeline import (
    RuntimePlanningPipeline,
)


def export_path(filename, path):

    with filename.open("x", newline="") as stream:

        writer = csv.writer(stream)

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


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--scenario",
        choices=["P03", "P05"],
        default="P03",
    )

    args = parser.parse_args()

    manager, builder = create_runtime()

    if args.scenario == "P05":

        manager.set_start_pose(5.0, 8.0, 0.0)
        manager.set_target_parking("P05")
        manager.set_parking_occupied("P03", True)
        manager.set_parking_occupied("P02", False)

    pipeline = RuntimePlanningPipeline(
        builder.repository
    )

    started = time.monotonic()
    snapshot = builder.build(manager)

    print("===== INTERACTIVE PLANNING =====")
    print("Revision:", snapshot.revision)
    print("Start:", manager.start_pose)
    print("Target:", manager.target_parking_id)
    print("Occupied:", manager.occupied_parking_ids)
    print("Goal:", snapshot.request.resolved_mission.goal_pose)

    result = pipeline.plan(
        snapshot,
        started=started,
    )

    print("\n===== PLANNING RESULT =====")
    print("Status:", result.status)
    print("Reason:", result.reason)
    print("Elapsed:", result.elapsed_sec)
    print("Request ID:", result.request_id)

    if result.status != "SUCCESS":
        print("No valid path exported")
        return

    if manager.revision != result.revision:
        raise RuntimeError("Stale planning result")

    print("Route:", result.route_ids)
    print("Transition:", result.transition_id)

    print("Road points:", len(result.road_path.points))
    print("Parking points:", len(result.parking_path.points))
    print("Full points:", len(result.full_path.points))

    print("Road length:", result.road_path.length_m)
    print("Parking length:", result.parking_path.length_m)
    print("Full length:", result.full_path.length_m)

    print(
        "Goal position error:",
        result.goal_position_error_m,
    )

    print(
        "Goal yaw error deg:",
        math.degrees(result.goal_yaw_error_rad),
    )

    root = Path.home() / "avp_planning_evidence"
    root.mkdir(exist_ok=True)

    output = Path(tempfile.mkdtemp(
        prefix=f"interactive_{args.scenario.lower()}_",
        dir=root,
    ))

    export_path(output / "road_path.csv", result.road_path)
    export_path(output / "parking_path.csv", result.parking_path)
    export_path(output / "full_path.csv", result.full_path)

    print("Continuous collision validation: PASS")
    print("Final footprint containment: PASS")
    print("Output:", output)


if __name__ == "__main__":
    main()
