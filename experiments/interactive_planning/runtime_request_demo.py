#!/usr/bin/env python3

"""Demonstrate dynamic AVP planning request construction."""

import math

from pathlib import Path

from avp_planning_core.config.loader import (
    load_planning_configuration,
)

from avp_planning_core.map.lanelet_map_repository import (
    LaneletMapRepository,
)

from avp_planning_core.models.geometry import Pose2D

from avp_planning_core.scenario import (
    RuntimeScenarioManager,
)

from avp_planning_core.scenario.runtime_request_builder import (
    RuntimeRequestBuilder,
)


ROOT = Path(__file__).resolve().parents[2]

CONFIG = (
    ROOT / "ros2_ws/src/avp_planning/config"
)

MAP = (
    ROOT / "simulation/maps/avp_parking_v1/"
    "avp_parking_v1.osm"
)

SCENARIO = MAP.parent / "scenarios/default.yaml"


def create_runtime(*, interactive=False):

    config_dir = (
        CONFIG.with_name("config_interactive")
        if interactive else CONFIG
    )

    configuration = load_planning_configuration(
        str(config_dir)
    )

    repository = LaneletMapRepository(
        MAP,
        SCENARIO,
        configuration.vehicle_params,
        map_id="avp_parking_v1",
        map_version="1.0.0",
    )

    builder = RuntimeRequestBuilder(
        repository=repository,
        configuration=configuration,
    )

    manager = RuntimeScenarioManager(
        default_scenario_path=SCENARIO,
        parking_ids=builder.parking_ids,
        default_start_pose=Pose2D(4.0, 8.0, 0.0),
        default_target_parking_id="P03",
    )

    return manager, builder


def show_request(title, snapshot):

    request = snapshot.request
    context = request.map_context
    resolved = request.resolved_mission
    goal = resolved.goal_pose

    print("\n=====", title, "=====")

    print("Revision:", snapshot.revision)
    print("Request ID:", request.context.request_id)

    print("Start pose:", request.start_state.pose)
    print("Start speed:", request.start_state.speed_mps)

    print(
        "Target:",
        resolved.mission.target_parking_id,
    )

    print("Goal pose:", goal)
    print("Goal yaw deg:", math.degrees(goal.yaw))

    print(
        "Approach lanelets:",
        resolved.approach_lanelet_ids,
    )

    print(
        "Allowed parking:",
        resolved.allowed_parking_ids,
    )

    print("Map SHA256:", context.metadata.map_sha256)
    print("Scenario SHA256:", context.scenario_sha256)
    print("Config SHA256:", request.context.config_sha256)

    print("Static obstacles:", len(context.static_obstacles))

    for obstacle in context.static_obstacles:
        print(
            obstacle.obstacle_id,
            "parking_id=",
            obstacle.parking_id,
        )

    print("Start footprint: PASS")
    print("Goal footprint: PASS")
    print("Planning request: VALID")


def main():

    manager, builder = create_runtime()

    base_context = (
        builder.repository.get_map_context()
    )

    print("Lanelet2 map loaded")
    print("Available parking IDs:", builder.parking_ids)

    # Scenario 1: default P03.
    first = builder.build(manager)

    show_request("DEFAULT P03 REQUEST", first)

    # Scenario 2: modified P05.
    manager.set_start_pose(5.0, 8.0, 0.0)
    manager.set_target_parking("P05")
    manager.set_parking_occupied("P03", True)
    manager.set_parking_occupied("P02", False)

    second = builder.build(manager)

    show_request("MODIFIED P05 REQUEST", second)

    a = first.request
    b = second.request

    assert first.revision == 0
    assert second.revision == 4

    assert a.start_state.pose == Pose2D(4.0, 8.0, 0.0)
    assert b.start_state.pose == Pose2D(5.0, 8.0, 0.0)

    assert a.resolved_mission.allowed_parking_ids == ("P03",)
    assert b.resolved_mission.allowed_parking_ids == ("P05",)

    assert a.context.request_id != b.context.request_id
    assert a.context.map_sha256 == b.context.map_sha256
    assert a.context.config_sha256 == b.context.config_sha256
    assert a.context.scenario_sha256 != b.context.scenario_sha256

    occupied = {
        item.parking_id
        for item in b.map_context.static_obstacles
        if item.parking_id is not None
    }

    assert occupied == {"P03", "P04", "P08", "P11"}

    assert (
        a.map_context.parking_areas
        is b.map_context.parking_areas
    )

    assert (
        builder.repository.get_map_context()
        is base_context
    )

    print("\n===== RUNTIME INTEGRATION =====")
    print("Map geometry reused: PASS")
    print("Original repository preserved: PASS")
    print("Dynamic obstacle geometry: PASS")
    print("Independent request snapshots: PASS")

    # One negative case: start outside the map.
    manager.set_start_pose(-10.0, -10.0, 0.0)

    try:
        builder.build(manager)
    except ValueError as exc:
        if not str(exc).startswith("INVALID_START_POSE"):
            raise
        print("Unsafe start rejected:", exc)
    else:
        raise RuntimeError(
            "Unsafe start was accepted"
        )

    print("\nD.4 Dynamic Planning Request: PASS")
    print("D.5 Dynamic Obstacle Geometry: PASS")


if __name__ == "__main__":
    main()
