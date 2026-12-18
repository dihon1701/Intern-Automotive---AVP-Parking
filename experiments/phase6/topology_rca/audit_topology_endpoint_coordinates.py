import json
import math
from pathlib import Path

BASE = Path(".")
model = json.loads(
    (BASE / "metadrive_lanelet2_model_fine.json").read_text()
)
topology = json.loads(
    (BASE / "metadrive_lanelet2_authoritative_topology_fine.json").read_text()
)

def lane_key(value):
    return tuple(value)

lanes = {
    lane_key(item["source_lane_id"]): item
    for item in model["lanelets"]
}
areas = {
    item["area_id"]: item
    for item in model["areas"]
}

def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])

def nearest_polygon_distance(point, polygon):
    return min(dist(point, p) for p in polygon)

def print_stats(name, distances, threshold=1e-6):
    passed = sum(d <= threshold for d in distances)
    print(
        f"{name}: {passed}/{len(distances)} endpoints "
        f"within {threshold:g} m; "
        f"max distance={max(distances, default=0):.12g} m"
    )

print("=" * 72)
print("1. LANELET -> LANELET")
print("=" * 72)

ll_distances = []
ll_failures = []

for edge in topology["lanelet_to_lanelet"]:
    src = lanes[lane_key(edge["source"]["source_lane_id"])]
    dst = lanes[lane_key(edge["target"]["source_lane_id"])]

    # Source lane ends; target lane starts.
    pairs = [
        (src["left_boundary"][-1], dst["left_boundary"][0], "left"),
        (src["right_boundary"][-1], dst["right_boundary"][0], "right"),
    ]

    for a, b, side in pairs:
        d = dist(a, b)
        ll_distances.append(d)
        if d > 1e-6:
            ll_failures.append((edge["edge_id"], side, d))

print_stats("Lanelet-Lanelet", ll_distances)

if ll_failures:
    print("FAILURES (first 10):")
    for item in ll_failures[:10]:
        print(" ", item)

print("\n" + "=" * 72)
print("2. LANELET -> AREA")
print("=" * 72)

la_distances = []
la_failures = []

for edge in topology["lanelet_to_area"]:
    lane = lanes[lane_key(edge["source"]["source_lane_id"])]
    area = areas[edge["target"]["area_id"]]
    polygon = area["polygon"]

    for side in ("left_boundary", "right_boundary"):
        point = lane[side][-1]
        d = nearest_polygon_distance(point, polygon)
        la_distances.append(d)

        if d > 1e-6:
            la_failures.append(
                (edge["edge_id"], area["area_id"], side, d)
            )

print_stats("Lanelet-Area", la_distances)

if la_failures:
    print("FAILURES (first 10):")
    for item in la_failures[:10]:
        print(" ", item)

print("\n" + "=" * 72)
print("3. AREA -> LANELET")
print("=" * 72)

al_distances = []
al_failures = []

for edge in topology["area_to_lanelet"]:
    area = areas[edge["source"]["area_id"]]
    lane = lanes[lane_key(edge["target"]["source_lane_id"])]
    polygon = area["polygon"]

    for side in ("left_boundary", "right_boundary"):
        point = lane[side][0]
        d = nearest_polygon_distance(point, polygon)
        al_distances.append(d)

        if d > 1e-6:
            al_failures.append(
                (edge["edge_id"], area["area_id"], side, d)
            )

print_stats("Area-Lanelet", al_distances)

if al_failures:
    print("FAILURES (first 10):")
    for item in al_failures[:10]:
        print(" ", item)

print("\n" + "=" * 72)
print("SUMMARY")
print("=" * 72)
print("Lanelets loaded:", len(lanes))
print("Areas loaded:", len(areas))
print("LL-LL endpoint failures:", len(ll_failures))
print("LL-A endpoint failures:", len(la_failures))
print("A-LL endpoint failures:", len(al_failures))
