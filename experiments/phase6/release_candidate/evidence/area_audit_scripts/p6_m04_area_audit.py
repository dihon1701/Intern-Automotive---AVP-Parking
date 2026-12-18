import json, math, hashlib
from pathlib import Path
from collections import defaultdict
from lanelet2.io import load, Origin
from lanelet2.projection import LocalCartesianProjector

OUT = Path.home() / "metadrive_lanelet2_phase6_remediation/P6_1_6_M04_identity_test"
OSM = OUT / "metadrive_lanelet2_candidate_fine.osm"
EXPECTED_SHA = "72c20f9cb00b1b6bb14ac1982134a128c1385ae8e499c851885691d05a7d5765"
TOL = 1e-6
checks = []

def check(v, label):
    checks.append(bool(v))
    print(f"[{'PASS' if v else 'FAIL'}] {label}")

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def key(v):
    return json.dumps(v, separators=(",", ":"))

def xy(p):
    return float(p.x), float(p.y)

def signed_area(p):
    return 0.5 * sum(
        p[i][0] * p[(i+1) % len(p)][1]
        - p[(i+1) % len(p)][0] * p[i][1]
        for i in range(len(p))
    )

def max_error(a, b):
    if len(a) != len(b):
        return float("inf")
    return max(
        math.hypot(x[0]-y[0], x[1]-y[1])
        for x, y in zip(a, b)
    )

print("========== A. INPUT INTEGRITY ==========")
before = sha(OSM)
print("OSM SHA256:", before)
check(before == EXPECTED_SHA, "OSM matches M04 exporter checkpoint")

model = json.loads((OUT / "metadrive_lanelet2_model_fine.json").read_text())
topo = json.loads((OUT / "metadrive_lanelet2_topology_candidates_fine.json").read_text())

print("\n========== B. RELOAD OSM ==========")
projector = LocalCartesianProjector(Origin(0.0, 0.0, 0.0))
m = load(str(OSM), projector)

lanelets = {
    str(x.attributes["source_lane_id"]): x
    for x in m.laneletLayer
}
areas = {
    str(x.attributes["source_area_id"]): x
    for x in m.areaLayer
}

check(len(lanelets) == len(model["lanelets"]), "Lanelet count matches model")
check(len(areas) == len(model["areas"]), "Area count matches model")
print("Lanelets:", len(lanelets), "Areas:", len(areas))

print("\n========== C. AREA RING GEOMETRY ==========")
area_point_ids = {}

for rec in model["areas"]:
    aid = rec["area_id"]
    area = areas.get(aid)

    if area is None:
        check(False, f"{aid}: exists after reload")
        continue

    bounds = area.outerBound
    check(len(bounds) == 1, f"{aid}: one outer ring")
    if len(bounds) != 1:
        continue

    ring = list(bounds[0])
    ids = [int(p.id) for p in ring]
    coords = [xy(p) for p in ring]
    area_point_ids[aid] = set(ids)

    expected = [tuple(map(float, p)) for p in rec["polygon"]]
    if signed_area(expected) > 0:
        expected.reverse()
    expected.append(expected[0])

    closed = len(ids) > 1 and ids[0] == ids[-1]
    clockwise = closed and signed_area(coords[:-1]) < 0
    err = max_error(coords, expected)

    print(
        f"{aid}: points={len(ring)}, expected={len(expected)}, "
        f"closed={closed}, clockwise={clockwise}, "
        f"max_error_m={err:.12g}"
    )

    check(len(ring) == len(expected), f"{aid}: ring point count")
    check(closed, f"{aid}: closure uses same Point ID")
    check(clockwise, f"{aid}: clockwise")
    check(err <= TOL, f"{aid}: polygon round-trip <= 1e-6 m")

print("\n========== D. LANELET-AREA POINT IDENTITY ==========")
incoming, outgoing = defaultdict(list), defaultdict(list)
access = []

for edge in topo["lanelet_to_area"]:
    lid = key(edge["source"]["source_lane_id"])
    aid = edge["target"]["area_id"]
    incoming[aid].append(lid)

    ll = lanelets.get(lid)
    ids = area_point_ids.get(aid, set())
    passed = False

    if ll is not None:
        endpoints = {
            int(ll.leftBound[-1].id),
            int(ll.rightBound[-1].id)
        }
        passed = len(endpoints) == 2 and endpoints.issubset(ids)

    access.append(passed)
    print(f"[{'PASS' if passed else 'FAIL'}] L->A {lid} -> {aid}")

for edge in topo["area_to_lanelet"]:
    aid = edge["source"]["area_id"]
    lid = key(edge["target"]["source_lane_id"])
    outgoing[aid].append(lid)

    ll = lanelets.get(lid)
    ids = area_point_ids.get(aid, set())
    passed = False

    if ll is not None:
        endpoints = {
            int(ll.leftBound[0].id),
            int(ll.rightBound[0].id)
        }
        passed = len(endpoints) == 2 and endpoints.issubset(ids)

    access.append(passed)
    print(f"[{'PASS' if passed else 'FAIL'}] A->L {aid} -> {lid}")

n_la = len(topo["lanelet_to_area"])
n_al = len(topo["area_to_lanelet"])

check(
    len(access) == n_la + n_al and all(access),
    "All Area access relations share Point IDs"
)

print("\n========== E. PER-AREA ACCESS COUNTS ==========")
for aid in sorted(areas):
    ni = len(incoming[aid])
    no = len(outgoing[aid])
    print(f"{aid}: incoming={ni}, outgoing={no}")
    check(ni == 2 and no == 2, f"{aid}: exactly 2 incoming + 2 outgoing")

print("\n========== F. IMMUTABILITY ==========")
after = sha(OSM)
print("Before:", before)
print("After: ", after)
check(before == after, "OSM unchanged by independent audit")

print("\n========== FINAL M04 AREA AUDIT ==========")
print(f"Checks passed: {sum(checks)}/{len(checks)}")
print("FINAL STATUS:", "PASS" if all(checks) else "FAIL")
