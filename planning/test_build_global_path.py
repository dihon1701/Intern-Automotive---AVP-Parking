import math

from pathlib import Path

from planning.global_route_planner import GlobalRoutePlanner


MAP_PATH = (
    Path(__file__).resolve().parents[1]
    / "simulation"
    / "maps"
    / "avp_parking_base_v3.osm"
)


def main():

    print("========== BUILD GLOBAL PATH TEST ==========")

    # 1. Initialize planner
    planner = GlobalRoutePlanner(MAP_PATH)

    print("\n===== INITIALIZATION =====")
    print("Map:", planner.map_path)
    print("Lanelet count:", len(planner.lanelets))

    # 2. Build Global Path
    print("\n===== BUILD GLOBAL PATH =====")

    global_path = planner.build_global_path(
        start_lanelet_id=1001,
        goal_lanelet_id=1003
    )

    # 3. Print route information
    print("\n===== ROUTE INFORMATION =====")

    print(
        "Start Lanelet:",
        global_path["start_lanelet_id"]
    )

    print(
        "Goal Lanelet:",
        global_path["goal_lanelet_id"]
    )

    print(
        "Route Lanelets:",
        global_path["lanelet_ids"]
    )

    # 4. Print waypoints
    print("\n===== GLOBAL WAYPOINTS =====")

    for index, waypoint in enumerate(
        global_path["waypoints"]
    ):

        print(
            f"Waypoint {index}: "
            f"x={waypoint['x']:.3f}, "
            f"y={waypoint['y']:.3f}, "
            f"z={waypoint['z']:.3f}, "
            f"yaw={waypoint['yaw']:.6f} rad"
        )

    # 5. Print path metadata
    print("\n===== PATH METADATA =====")

    print(
        "Number of waypoints:",
        global_path["num_waypoints"]
    )

    print(
        f"Path length: {global_path['length']:.3f} m"
    )

    # 6. Validate result
    print("\n===== VALIDATION =====")

    assert global_path["start_lanelet_id"] == 1001

    assert global_path["goal_lanelet_id"] == 1003

    assert global_path["lanelet_ids"] == [1001, 1003]

    assert global_path["num_waypoints"] == 5

    assert len(global_path["waypoints"]) == 5

    assert math.isclose(
        global_path["length"],
        41.5,
        abs_tol=1e-6
    )

    for waypoint in global_path["waypoints"]:

        assert set(waypoint.keys()) == {
            "x", "y", "z", "yaw"
        }

        assert all(
            math.isfinite(value)
            for value in waypoint.values()
        )

    for waypoint in global_path["waypoints"]:

        assert math.isclose(
            waypoint["yaw"],
            0.0,
            abs_tol=1e-6
        )

    print("Start Lanelet: PASSED")
    print("Goal Lanelet: PASSED")
    print("Lanelet sequence: PASSED")
    print("Waypoint count: PASSED")
    print("Waypoint structure: PASSED")
    print("Finite coordinates and headings: PASSED")
    print("Heading validation: PASSED")
    print("Path length: PASSED")

    print("\nBUILD GLOBAL PATH TEST PASSED")


if __name__ == "__main__":
    main()
