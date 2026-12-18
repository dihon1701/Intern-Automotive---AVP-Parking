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

    print("========== GLOBAL PATH FROM POSE TEST ==========")

    planner = GlobalRoutePlanner(MAP_PATH)

    # Vehicle starts at x=5 on Lanelet 1001.
    # Goal is the end of Lanelet 1003.
    result = planner.build_global_path_from_pose(
        x=5.0,
        y=0.0,
        yaw=0.0,
        goal_lanelet_id=1003,
    )

    print("\n===== ROUTE INFORMATION =====")

    print(f"Start Lanelet: {result['start_lanelet_id']}")
    print(f"Goal Lanelet: {result['goal_lanelet_id']}")
    print(f"Route Lanelets: {result['lanelet_ids']}")

    print("\n===== VEHICLE MATCHING =====")

    match = result["start_match"]

    print(f"Matched Lanelet: {match['lanelet_id']}")
    print(f"Distance: {match['distance']:.6f} m")
    print(f"Heading error: {math.degrees(match['heading_error']):.2f} deg")

    print("\n===== GLOBAL WAYPOINTS =====")

    for i, waypoint in enumerate(result["waypoints"]):

        print(
            f"Waypoint {i}: "
            f"x={waypoint['x']:.3f}, "
            f"y={waypoint['y']:.3f}, "
            f"yaw={math.degrees(waypoint['yaw']):.2f} deg"
        )

    print("\n===== PATH SUMMARY =====")

    print(f"Number of waypoints: {result['num_waypoints']}")
    print(f"Path length: {result['length']:.3f} m")

    # Assertions
    assert result["start_lanelet_id"] == 1001
    assert result["goal_lanelet_id"] == 1003

    assert result["lanelet_ids"] == [1001, 1003]

    assert result["num_waypoints"] == 5

    # The path must start from vehicle projection, not x=0.
    assert abs(result["waypoints"][0]["x"] - 5.0) < 1e-3
    assert abs(result["waypoints"][0]["y"]) < 1e-3

    # The path must end at the end of Lanelet 1003.
    assert abs(result["waypoints"][-1]["x"] - 41.5) < 1e-3

    # All headings should be approximately zero.
    for waypoint in result["waypoints"]:
        assert abs(waypoint["yaw"]) < 1e-6

    # Expected path length: 41.5 - 5.0 = 36.5 m.
    assert abs(result["length"] - 36.5) < 1e-3

    print("\nGLOBAL PATH FROM POSE TEST PASSED")


if __name__ == "__main__":
    main()
