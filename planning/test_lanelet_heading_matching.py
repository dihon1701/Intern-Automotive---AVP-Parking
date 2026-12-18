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

    print("========== LANELET HEADING MATCHING TEST ==========")

    planner = GlobalRoutePlanner(MAP_PATH)

    test_cases = [
        {
            "name": "Vehicle on Lanelet 1001, forward",
            "x": 5.0,
            "y": 0.0,
            "yaw": 0.0,
            "expected_lanelet": 1001,
        },
        {
            "name": "Vehicle on Lanelet 1003, forward",
            "x": 35.0,
            "y": 0.0,
            "yaw": 0.0,
            "expected_lanelet": 1003,
        },
        {
            "name": "Vehicle on Lanelet 1002, reverse X direction",
            "x": 35.0,
            "y": 3.5,
            "yaw": math.pi,
            "expected_lanelet": 1002,
        },
    ]

    for test in test_cases:

        print(f"\n===== {test['name']} =====")

        result = planner.match_lanelet_by_pose(
            x=test["x"],
            y=test["y"],
            yaw=test["yaw"],
        )

        heading_error_deg = math.degrees(
            result["heading_error"]
        )

        lanelet_heading_deg = math.degrees(
            result["lanelet_heading"]
        )

        print(
            f"Vehicle pose: "
            f"x={test['x']}, "
            f"y={test['y']}, "
            f"yaw={math.degrees(test['yaw']):.2f} deg"
        )

        print(f"Matched Lanelet: {result['lanelet_id']}")
        print(f"Distance: {result['distance']:.6f} m")
        print(f"Lanelet heading: {lanelet_heading_deg:.2f} deg")
        print(f"Heading error: {heading_error_deg:.2f} deg")
        print(f"Nearest point: {result['nearest_point']}")

        assert result["lanelet_id"] == test["expected_lanelet"], (
            f"Expected Lanelet {test['expected_lanelet']}, "
            f"got {result['lanelet_id']}"
        )

        assert result["heading_error"] <= math.pi / 4

        assert math.isfinite(result["distance"])
    # Test 4: Vehicle has wrong heading on Lanelet 1003.
    # Lanelet 1002 has matching heading but is 3.5 m away.
    print("\n===== Vehicle with wrong heading =====")

    try:
        planner.match_lanelet_by_pose(
            x=35.0,
            y=0.0,
            yaw=math.pi,
            max_distance=2.0,
        )

        raise AssertionError(
            "Expected matching to fail due to excessive distance"
        )

    except RuntimeError as error:
        print(f"Matching rejected: {error}")

    # Test 5: Vehicle is far outside the map.
    print("\n===== Vehicle outside the map =====")

    try:
        planner.match_lanelet_by_pose(
            x=100.0,
            y=100.0,
            yaw=0.0,
            max_distance=2.0,
        )

        raise AssertionError(
            "Expected matching to fail outside the map"
        )

    except RuntimeError as error:
        print(f"Matching rejected: {error}")


    # Test 6: Vehicle approaching the junction from Lanelet 1001
    print("\n===== Vehicle before junction =====")

    result = planner.match_lanelet_by_pose(
        x=20.5,
        y=0.0,
        yaw=0.0,
    )

    print(f"Matched Lanelet: {result['lanelet_id']}")

    assert result["lanelet_id"] == 1001

    # Test 7: Vehicle passing the junction into Lanelet 1003
    print("\n===== Vehicle after junction =====")

    result = planner.match_lanelet_by_pose(
        x=21.0,
        y=0.0,
        yaw=0.0,
    )

    print(f"Matched Lanelet: {result['lanelet_id']}")

    assert result["lanelet_id"] == 1003

    # Test 8: Vehicle between Lanelet 1002 and 1003,
    # heading toward +X
    print("\n===== Vehicle between two Lanelets, heading +X =====")

    result = planner.match_lanelet_by_pose(
        x=35.0,
        y=1.75,
        yaw=0.0,
    )

    print(f"Matched Lanelet: {result['lanelet_id']}")
    print(f"Distance: {result['distance']:.3f} m")

    assert result["lanelet_id"] == 1003
    assert abs(result["distance"] - 1.75) < 1e-3

    # Test 9: Same position, but heading toward -X
    print("\n===== Vehicle between two Lanelets, heading -X =====")

    result = planner.match_lanelet_by_pose(
        x=35.0,
        y=1.75,
        yaw=math.pi,
    )

    print(f"Matched Lanelet: {result['lanelet_id']}")
    print(f"Distance: {result['distance']:.3f} m")

    assert result["lanelet_id"] == 1002
    assert abs(result["distance"] - 1.75) < 1e-3

    # Test 10: Vehicle exactly at the junction
    print("\n===== Vehicle exactly at junction =====")

    result = planner.match_lanelet_by_pose(
        x=20.75,
        y=0.0,
        yaw=0.0,
    )

    print(f"Matched Lanelet: {result['lanelet_id']}")
    print(f"Distance: {result['distance']:.6f} m")

    # Both Lanelets are valid at the shared endpoint.
    assert result["lanelet_id"] in (1001, 1003)
    assert result["distance"] < 1e-3
    print("\nHEADING MATCHING TEST PASSED")


if __name__ == "__main__":
    main()
