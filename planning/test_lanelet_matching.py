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

    print("========== LANELET GEOMETRIC MATCHING TEST ==========")

    planner = GlobalRoutePlanner(MAP_PATH)

    test_cases = [
        {
            "name": "Vehicle on Lanelet 1001",
            "x": 5.0,
            "y": 0.0,
            "expected_lanelet": 1001,
        },
        {
            "name": "Vehicle on Lanelet 1003",
            "x": 35.0,
            "y": 0.0,
            "expected_lanelet": 1003,
        },
        {
            "name": "Vehicle on Lanelet 1002",
            "x": 35.0,
            "y": 3.5,
            "expected_lanelet": 1002,
        },
    ]

    for test in test_cases:

        print(f"\n===== {test['name']} =====")

        result = planner.find_nearest_lanelet(
            test["x"],
            test["y"]
        )

        print(f"Vehicle position: ({test['x']}, {test['y']})")
        print(f"Matched Lanelet: {result['lanelet_id']}")
        print(f"Distance: {result['distance']:.6f} m")
        print(f"Nearest point: {result['nearest_point']}")
        print(f"Segment index: {result['segment_index']}")

        assert result["lanelet_id"] == test["expected_lanelet"], (
            f"Expected Lanelet {test['expected_lanelet']}, "
            f"got {result['lanelet_id']}"
        )

        assert math.isfinite(result["distance"])

    print("\nGEOMETRIC MATCHING TEST PASSED")


if __name__ == "__main__":
    main()
