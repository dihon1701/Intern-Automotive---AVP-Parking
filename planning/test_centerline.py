from pathlib import Path

from planning.global_route_planner import GlobalRoutePlanner

MAP_PATH = (
    Path(__file__).resolve().parents[1]
    / "simulation"
    / "maps"
    / "avp_parking_base_v3.osm"
)


def main():
    planner = GlobalRoutePlanner(MAP_PATH)

    print("========== LANELET CENTERLINE TEST ==========")

    for lanelet_id in [1001, 1002, 1003]:
        lanelet = planner.get_lanelet_by_id(lanelet_id)

        print(f"\n===== LANELET {lanelet_id} =====")

        centerline = lanelet.centerline

        print("Centerline type:", type(centerline))
        print("Number of points:", len(centerline))

        for index, point in enumerate(centerline):
            print(
                f"Point {index}: "
                f"x={point.x:.3f}, "
                f"y={point.y:.3f}, "
                f"z={point.z:.3f}"
            )


if __name__ == "__main__":
    main()
