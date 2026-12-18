import math

from pathlib import Path

from planning.global_route_planner import GlobalRoutePlanner


MAP_PATH = (
    Path(__file__).resolve().parents[1]
    / "simulation"
    / "maps"
    / "avp_parking_base_v3.osm"
)


def print_trajectory(waypoints, headings):

    print("\n===== WAYPOINTS WITH HEADINGS =====")

    for index, (waypoint, heading) in enumerate(
        zip(waypoints, headings)
    ):

        x, y, z = waypoint

        heading_deg = math.degrees(heading)

        print(
            f"Waypoint {index}: "
            f"x={x:.3f}, "
            f"y={y:.3f}, "
            f"z={z:.3f}, "
            f"yaw={heading:.6f} rad, "
            f"yaw={heading_deg:.3f} deg"
        )


def main():

    print("========== GLOBAL ROUTE PLANNER TEST ==========")

    planner = GlobalRoutePlanner(MAP_PATH)

    # ==========================================
    # TEST 1: ROUTE 1001 -> 1003
    # ==========================================

    print("\n========== TEST 1: LANELET 1001 -> 1003 ==========")

    result = planner.plan_route(
        start_lanelet_id=1001,
        goal_lanelet_id=1003
    )

    print("Route Lanelets:", result["lanelet_ids"])

    waypoints = planner.extract_waypoints(
        result["lanelet_path"]
    )

    headings = planner.calculate_headings(waypoints)

    print_trajectory(waypoints, headings)

    print("\n===== VALIDATION TEST 1 =====")

    assert len(waypoints) == 5
    assert len(headings) == len(waypoints)

    for heading in headings:
        assert math.isclose(
            heading,
            0.0,
            abs_tol=1e-6
        )

    print("Waypoint count: PASSED")
    print("Heading count: PASSED")
    print("Positive X direction: PASSED")
    print("Final waypoint heading: PASSED")

    # ==========================================
    # TEST 2: LANELET 1002
    # ==========================================

    print("\n========== TEST 2: LANELET 1002 ==========")

    lanelet_1002 = planner.get_lanelet_by_id(1002)

    waypoints_1002 = planner.extract_waypoints(
        [lanelet_1002]
    )

    headings_1002 = planner.calculate_headings(
        waypoints_1002
    )

    print_trajectory(
        waypoints_1002,
        headings_1002
    )

    print("\n===== VALIDATION TEST 2 =====")

    assert len(waypoints_1002) == 4
    assert len(headings_1002) == len(waypoints_1002)

    for heading in headings_1002:
        assert math.isclose(
            heading,
            math.pi,
            abs_tol=1e-6
        )

    print("Waypoint count: PASSED")
    print("Heading count: PASSED")
    print("Negative X direction: PASSED")
    print("Final waypoint heading: PASSED")

    print("\n========== ALL TESTS PASSED ==========")


if __name__ == "__main__":
    main()
