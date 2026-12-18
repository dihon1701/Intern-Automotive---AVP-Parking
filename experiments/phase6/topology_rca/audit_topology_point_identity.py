import json
from pathlib import Path
from lanelet2.io import Origin, load
from lanelet2.projection import UtmProjector

BASE = Path(".")
topology = json.loads(
    (BASE / "metadrive_lanelet2_authoritative_topology_fine.json").read_text()
)
lane_map = load(
    str(BASE / "metadrive_lanelet2_candidate_fine.osm"),
    UtmProjector(Origin(0, 0))
)

def lane_key(value):
    return tuple(value)

lanelets = {
    lane_key(json.loads(ll.attributes["source_lane_id"])): ll
    for ll in lane_map.laneletLayer
}

areas = {
    area.attributes["source_area_id"]: area
    for area in lane_map.areaLayer
}

def point_id(point):
    return point.id

def area_point_ids(area):
    return {
        point_id(point)
        for ring in area.outerBound
        for point in ring
    }

ll_total = ll_pass = 0
ll_failures = []

for edge in topology["lanelet_to_lanelet"]:
    src = lanelets[lane_key(edge["source"]["source_lane_id"])]
    dst = lanelets[lane_key(edge["target"]["source_lane_id"])]

    for side in ("leftBound", "rightBound"):
        a = point_id(getattr(src, side)[-1])
        b = point_id(getattr(dst, side)[0])
        ll_total += 1
        if a == b:
            ll_pass += 1
        else:
            ll_failures.append((edge["edge_id"], side, a, b))

la_total = la_pass = 0
la_failures = []

for edge in topology["lanelet_to_area"]:
    src = lanelets[lane_key(edge["source"]["source_lane_id"])]
    dst = areas[edge["target"]["area_id"]]
    ids = area_point_ids(dst)

    for side in ("leftBound", "rightBound"):
        pid = point_id(getattr(src, side)[-1])
        la_total += 1
        if pid in ids:
            la_pass += 1
        else:
            la_failures.append((edge["edge_id"], side, pid, dst.attributes["source_area_id"]))

al_total = al_pass = 0
al_failures = []

for edge in topology["area_to_lanelet"]:
    src = areas[edge["source"]["area_id"]]
    dst = lanelets[lane_key(edge["target"]["source_lane_id"])]
    ids = area_point_ids(src)

    for side in ("leftBound", "rightBound"):
        pid = point_id(getattr(dst, side)[0])
        al_total += 1
        if pid in ids:
            al_pass += 1
        else:
            al_failures.append((edge["edge_id"], side, pid, src.attributes["source_area_id"]))

print("=" * 72)
print("LANELET -> LANELET")
print(f"Point identity: {ll_pass}/{ll_total} PASS")
print("Failures:", len(ll_failures))
for item in ll_failures[:10]:
    print(" ", item)

print("\nLANELET -> AREA")
print(f"Point identity: {la_pass}/{la_total} PASS")
print("Failures:", len(la_failures))
for item in la_failures[:10]:
    print(" ", item)

print("\nAREA -> LANELET")
print(f"Point identity: {al_pass}/{al_total} PASS")
print("Failures:", len(al_failures))
for item in al_failures[:10]:
    print(" ", item)

print("\n" + "=" * 72)
print("TOTAL")
print(f"PASS: {ll_pass + la_pass + al_pass}/"
      f"{ll_total + la_total + al_total}")
print("FAIL:", len(ll_failures) + len(la_failures) + len(al_failures))
