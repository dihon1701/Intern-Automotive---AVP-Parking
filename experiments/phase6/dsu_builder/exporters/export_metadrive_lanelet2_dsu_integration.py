
import json
import math
import os
import sys
from pathlib import Path

from config_loader import load_config
from io_utils import read_json, write_json_atomic
from validation import require_dict, require_fields, require_list

BUILDER_DIR = Path(__file__).resolve().parent.parent / "src"
sys.path.insert(0, str(BUILDER_DIR))
from point_identity_builder import build_identity_map

import lanelet2
import lanelet2.core as core
import lanelet2.io as lanelet_io
import lanelet2.projection as projection
import lanelet2.routing as routing
import lanelet2.traffic_rules as traffic_rules


# ============================================================
# 1. FILES
# ============================================================

CONFIG_FILE = os.environ.get("AVP_CONFIG_FILE")
OUTPUT_DIR = os.environ.get("AVP_OUTPUT_DIR")

if not CONFIG_FILE or not OUTPUT_DIR:
    raise RuntimeError(
        "AVP_CONFIG_FILE and AVP_OUTPUT_DIR are required"
    )

PIPELINE_CONFIG = load_config(CONFIG_FILE)
OUTPUT_DIR = Path(os.path.abspath(os.path.expanduser(OUTPUT_DIR)))

MODEL_FILE = OUTPUT_DIR / "metadrive_lanelet2_model_fine.json"
TOPOLOGY_FILE = OUTPUT_DIR / "metadrive_lanelet2_topology_candidates_fine.json"

OUTPUT_FILE = OUTPUT_DIR / "metadrive_lanelet2_candidate_fine.osm"

# Do not overwrite any existing candidate.
if OUTPUT_FILE.exists():
    raise FileExistsError(
        f"{OUTPUT_FILE} already exists. "
        "Preserve it and choose a new output version."
    )

# Coordinate precision used only for matching/reusing geometry.
COORD_DIGITS = 8


# ============================================================
# 2. LOAD INPUT DATA
# ============================================================

if not MODEL_FILE.is_file():
    raise FileNotFoundError(f"Model file not found: {MODEL_FILE}")

if not TOPOLOGY_FILE.is_file():
    raise FileNotFoundError(f"Topology file not found: {TOPOLOGY_FILE}")

model = read_json(MODEL_FILE)
topology = read_json(TOPOLOGY_FILE)

require_dict(model, "Lanelet2 model")
require_fields(model, ["lanelets", "areas"], "Lanelet2 model")
require_list(model["lanelets"], "model.lanelets")
require_list(model["areas"], "model.areas")

require_dict(topology, "topology")
require_fields(
    topology,
    [
        "metadata",
        "lanelet_to_lanelet",
        "lanelet_to_area",
        "area_to_lanelet",
        "geometry_only_candidates",
        "unmapped_edges",
    ],
    "topology",
)
require_dict(topology["metadata"], "topology.metadata")
require_fields(
    topology["metadata"],
    ["lanelet_count", "area_count"],
    "topology.metadata",
)

for key in (
    "lanelet_to_lanelet",
    "lanelet_to_area",
    "area_to_lanelet",
    "geometry_only_candidates",
    "unmapped_edges",
):
    require_list(topology[key], f"topology.{key}")

lanelet_records = model["lanelets"]
area_records = model["areas"]

# Build point identities from the authoritative model and topology.
identity_map = build_identity_map(model, topology)


def freeze_token(value):
    if isinstance(value, list):
        return tuple(freeze_token(item) for item in value)
    if isinstance(value, tuple):
        return tuple(freeze_token(item) for item in value)
    return value


identity_by_token = {
    freeze_token(item["token"]): item
    for item in identity_map["points"]
}

if len(identity_by_token) != identity_map["metadata"]["token_count"]:
    raise ValueError("Duplicate token in DSU identity map")

source_edges = topology["lanelet_to_lanelet"]
geometry_only_candidates = topology["geometry_only_candidates"]

expected_lanelet_count = topology["metadata"]["lanelet_count"]
expected_area_count = topology["metadata"]["area_count"]

assert isinstance(expected_lanelet_count, int) and not isinstance(
    expected_lanelet_count, bool
) and expected_lanelet_count >= 0

assert isinstance(expected_area_count, int) and not isinstance(
    expected_area_count, bool
) and expected_area_count >= 0

assert len(lanelet_records) == expected_lanelet_count, (
    "Model/topology Lanelet count mismatch",
    len(lanelet_records),
    expected_lanelet_count,
)
assert len(area_records) == expected_area_count, (
    "Model/topology Area count mismatch",
    len(area_records),
    expected_area_count,
)

# Unmapped source relationships remain forbidden.
assert len(topology["unmapped_edges"]) == 0

print("========== INPUT VALIDATION ==========")
print("Lanelets:", len(lanelet_records))
print("Areas:", len(area_records))
print("Lanelet -> Lanelet:", len(source_edges))
print("Lanelet -> Area:", len(topology["lanelet_to_area"]))
print("Area -> Lanelet:", len(topology["area_to_lanelet"]))
print("Unmapped edges:", len(topology["unmapped_edges"]))


# ============================================================
# 3. HELPERS
# ============================================================

def source_id_key(source_id):
    """Stable key for a MetaDrive source lane ID."""
    return json.dumps(source_id, separators=(",", ":"))


DUPLICATE_GEOMETRY_TOL = 1e-6


def same_boundary(a, b):
    if len(a) != len(b):
        return False

    forward = all(
        math.hypot(
            float(x1) - float(x2),
            float(y1) - float(y2),
        ) <= DUPLICATE_GEOMETRY_TOL
        for (x1, y1), (x2, y2) in zip(a, b)
    )

    reverse = all(
        math.hypot(
            float(x1) - float(x2),
            float(y1) - float(y2),
        ) <= DUPLICATE_GEOMETRY_TOL
        for (x1, y1), (x2, y2) in zip(a, reversed(b))
    )

    return forward or reverse


def same_lanelet_geometry(a, b):
    direct = (
        same_boundary(a["left_boundary"], b["left_boundary"])
        and same_boundary(a["right_boundary"], b["right_boundary"])
    )

    swapped = (
        same_boundary(a["left_boundary"], b["right_boundary"])
        and same_boundary(a["right_boundary"], b["left_boundary"])
    )

    return direct or swapped


def find_duplicate_lanelet_groups(records):
    """Group geometrically identical Lanelets using both boundaries."""
    parent = list(range(len(records)))

    def find(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    def union(a, b):
        root_a = find(a)
        root_b = find(b)
        if root_a != root_b:
            parent[root_b] = root_a

    for i in range(len(records)):
        for j in range(i + 1, len(records)):
            if same_lanelet_geometry(records[i], records[j]):
                union(i, j)

    components = {}
    for index, record in enumerate(records):
        components.setdefault(find(index), []).append(
            source_id_key(record["source_lane_id"])
        )

    groups = [
        sorted(members)
        for members in components.values()
        if len(members) > 1
    ]
    groups.sort(key=lambda members: members[0])
    return groups


def coordinate_key(x, y):
    return (
        round(float(x), COORD_DIGITS),
        round(float(y), COORD_DIGITS),
    )


def signed_polygon_area(points):
    """Signed area; positive = CCW, negative = clockwise."""
    total = 0.0

    for i in range(len(points)):
        x1, y1 = points[i]
        x2, y2 = points[(i + 1) % len(points)]

        total += x1 * y2 - x2 * y1

    return 0.5 * total


# ============================================================
# 4. LANELET2 MAP AND PROJECTOR
# ============================================================

origin = lanelet_io.Origin(0.0, 0.0, 0.0)
projector = projection.LocalCartesianProjector(origin)

lanelet_map = core.LaneletMap()

# Point3d objects are shared only through DSU topology identities.
point_cache = {}
identity_coordinates = {}
used_identity_tokens = set()


def get_dsu_point(token, x, y):
    token = freeze_token(token)

    if token not in identity_by_token:
        raise KeyError(f"Unknown DSU point token: {token}")

    item = identity_by_token[token]
    expected_coordinate = coordinate_key(
        item["coordinate"][0],
        item["coordinate"][1],
    )
    actual_coordinate = coordinate_key(x, y)

    if actual_coordinate != expected_coordinate:
        raise ValueError(
            f"DSU token coordinate mismatch: {token}: "
            f"{actual_coordinate} != {expected_coordinate}"
        )

    identity = freeze_token(item["identity"])
    previous_coordinate = identity_coordinates.get(identity)

    if previous_coordinate is not None and previous_coordinate != expected_coordinate:
        raise ValueError(
            f"One DSU identity maps to different coordinates: {identity}"
        )

    identity_coordinates[identity] = expected_coordinate

    if identity not in point_cache:
        point_cache[identity] = core.Point3d(
            core.getId(),
            float(x),
            float(y),
            0.0,
        )

    used_identity_tokens.add(token)
    return point_cache[identity]


def make_lanelet_boundary(source_id, side, coordinates):
    if len(coordinates) < 2:
        raise ValueError("A boundary must contain at least 2 points.")

    points = [
        get_dsu_point(
            ("L", freeze_token(source_id), side, index),
            x,
            y,
        )
        for index, (x, y) in enumerate(coordinates)
    ]

    # Do not reuse LineString3d objects across different Lanelets.
    return core.LineString3d(core.getId(), points)


# ============================================================
# 5. CREATE 40 LANELETS
# ============================================================

source_lane_to_object = {}
source_lane_to_key = {}

for record in lanelet_records:

    source_id = record["source_lane_id"]
    source_key = source_id_key(source_id)

    if source_key in source_lane_to_object:
        raise ValueError(f"Duplicate source lane ID: {source_id}")

    left_bound = make_lanelet_boundary(
        source_id,
        "left_boundary",
        record["left_boundary"],
    )
    right_bound = make_lanelet_boundary(
        source_id,
        "right_boundary",
        record["right_boundary"],
    )

    attributes = core.AttributeMap({
        "type": "lanelet",
        "subtype": "road",
        "location": "urban",
        "participant:vehicle": "yes",
        "one_way": "yes",

        # Preserve source information in OSM tags.
        "source_lane_id": source_key,
        "source_role": str(record["source_role"]),
        "source_lane_type": str(record["lane_type"]),
        "source_length_m": str(record["length"]),
        "source_width_m": str(record["width"]),
    })

    lanelet = core.Lanelet(
        core.getId(),
        left_bound,
        right_bound,
        attributes,
    )

    lanelet_map.add(lanelet)

    source_lane_to_object[source_key] = lanelet
    source_lane_to_key[lanelet.id] = source_key


print("\n========== LANELET CREATION ==========")
print("Created Lanelets:", len(source_lane_to_object))


# ============================================================
# 6. CREATE 4 PARKING AREAS
# ============================================================

source_area_to_object = {}

for record in area_records:

    area_id = record["area_id"]

    if area_id in source_area_to_object:
        raise ValueError(f"Duplicate Area ID: {area_id}")

    # Keep each original vertex index attached to its coordinate.
    indexed_polygon = [
        (index, float(x), float(y))
        for index, (x, y) in enumerate(record["polygon"])
    ]

    if len(indexed_polygon) < 3:
        raise ValueError(f"Invalid polygon: {area_id}")

    polygon_coordinates = [
        (x, y) for _, x, y in indexed_polygon
    ]

    # Enforce clockwise outer boundary without losing original indices.
    signed_area = signed_polygon_area(polygon_coordinates)

    if abs(signed_area) < 1e-8:
        raise ValueError(f"Degenerate Area polygon: {area_id}")

    if signed_area > 0:
        indexed_polygon.reverse()

    # Close the ring by reusing the first Point3d.
    ring_points = [
        get_dsu_point(
            ("A", area_id, original_index),
            x,
            y,
        )
        for original_index, x, y in indexed_polygon
    ]

    if ring_points[0].id != ring_points[-1].id:
        ring_points.append(ring_points[0])

    outer_ring = core.LineString3d(
        core.getId(),
        ring_points,
    )

    attributes = core.AttributeMap({
        "type": "multipolygon",
        "subtype": "parking",
        "source_area_id": area_id,
        "source_lane_ids": json.dumps(
            record["source_lane_ids"],
            separators=(",", ":"),
        ),
    })

    area = core.Area(
        core.getId(),
        [outer_ring],
        [],
        attributes,
    )

    lanelet_map.add(area)
    source_area_to_object[area_id] = area

    print(
        f"{area_id}: "
        f"points={len(ring_points)}, "
        f"clockwise={signed_area < 0}, "
        f"closed={ring_points[0].id == ring_points[-1].id}"
    )


print("\n========== AREA CREATION ==========")
print("Created Areas:", len(source_area_to_object))

unused_tokens = set(identity_by_token) - used_identity_tokens
unknown_tokens = used_identity_tokens - set(identity_by_token)

if unknown_tokens or unused_tokens:
    raise ValueError(
        "DSU token coverage failure: "
        f"used={len(used_identity_tokens)}, "
        f"expected={len(identity_by_token)}, "
        f"unused={len(unused_tokens)}, "
        f"unknown={len(unknown_tokens)}"
    )

print("\n========== DSU IDENTITY COVERAGE ==========")
print("DSU tokens:", len(identity_by_token))
print("Used tokens:", len(used_identity_tokens))
print("Unique Point3d identities:", len(point_cache))
print("[PASS] Every DSU token was consumed exactly once.")


# ============================================================
# 7. MAP COUNTS BEFORE WRITING
# ============================================================

print("\n========== MAP BEFORE EXPORT ==========")
print("Lanelets:", len(lanelet_map.laneletLayer))
print("Areas:", len(lanelet_map.areaLayer))
print("LineStrings:", len(lanelet_map.lineStringLayer))
print("Points:", len(lanelet_map.pointLayer))


# ============================================================
# 8. WRITE OSM
# ============================================================

lanelet_io.write(
    str(OUTPUT_FILE),
    lanelet_map,
    projector,
)

print("\n[PASS] OSM written:", OUTPUT_FILE)
print("File size:", OUTPUT_FILE.stat().st_size, "bytes")


# ============================================================
# 9. READ OSM BACK
# ============================================================

loaded_map = lanelet_io.load(
    str(OUTPUT_FILE),
    projector,
)

print("\n========== RELOADED MAP ==========")
print("Lanelets:", len(loaded_map.laneletLayer))
print("Areas:", len(loaded_map.areaLayer))
print("LineStrings:", len(loaded_map.lineStringLayer))
print("Points:", len(loaded_map.pointLayer))


# ============================================================
# 10. VERIFY SOURCE IDs AFTER RELOAD
# ============================================================

loaded_lanelets = {}

for lanelet in loaded_map.laneletLayer:
    source_key = str(lanelet.attributes["source_lane_id"])

    if source_key in loaded_lanelets:
        raise ValueError(
            f"Duplicate source ID after reload: {source_key}"
        )

    loaded_lanelets[source_key] = lanelet


loaded_areas = {}

for area in loaded_map.areaLayer:
    area_id = str(area.attributes["source_area_id"])

    if area_id in loaded_areas:
        raise ValueError(f"Duplicate Area ID after reload: {area_id}")

    loaded_areas[area_id] = area


print("\n========== SOURCE ID VALIDATION ==========")
print("Loaded source Lanelet IDs:", len(loaded_lanelets))
print("Loaded source Area IDs:", len(loaded_areas))

assert set(loaded_lanelets) == set(source_lane_to_object)
assert set(loaded_areas) == set(source_area_to_object)


# ============================================================
# 11. VERIFY LANELET GEOMETRY AFTER RELOAD
# ============================================================

max_geometry_error = 0.0
geometry_point_count = 0

for record in lanelet_records:

    source_key = source_id_key(record["source_lane_id"])
    lanelet = loaded_lanelets[source_key]

    for bound_name in ("left_boundary", "right_boundary"):

        expected = record[bound_name]

        if bound_name == "left_boundary":
            actual = list(lanelet.leftBound)
        else:
            actual = list(lanelet.rightBound)

        if len(expected) != len(actual):
            raise ValueError(
                f"Point count mismatch: {source_key}, {bound_name}: "
                f"{len(expected)} != {len(actual)}"
            )

        for (x, y), point in zip(expected, actual):
            error = math.hypot(
                float(x) - point.x,
                float(y) - point.y,
            )

            max_geometry_error = max(
                max_geometry_error,
                error,
            )

            geometry_point_count += 1


print("\n========== GEOMETRY ROUND-TRIP ==========")
print("Compared boundary points:", geometry_point_count)
print("Maximum coordinate error:", max_geometry_error, "m")


# ============================================================
# 12. BUILD LANELET2 ROUTING GRAPH
# ============================================================

rules = traffic_rules.create("de", "vehicle")

routing_graph = routing.RoutingGraph(
    loaded_map,
    rules,
)

validity_errors = routing_graph.checkValidity(False)

if validity_errors is None:
    validity_errors = []

print("\n========== ROUTING GRAPH ==========")
print("Validity errors:", len(validity_errors))


# ============================================================
# 13. EXTRACT ACTUAL FOLLOWING EDGES
# ============================================================

actual_edges = set()

for lanelet in loaded_map.laneletLayer:

    source_key = str(lanelet.attributes["source_lane_id"])

    for following_lanelet in routing_graph.following(lanelet):

        target_key = str(
            following_lanelet.attributes["source_lane_id"]
        )

        actual_edges.add((source_key, target_key))


# Expected edges from MetaDrive source graph.
expected_edges = set()

for edge in source_edges:

    source_key = source_id_key(
        edge["source"]["source_lane_id"]
    )

    target_key = source_id_key(
        edge["target"]["source_lane_id"]
    )

    expected_edges.add((source_key, target_key))


missing_edges = expected_edges - actual_edges
extra_edges = actual_edges - expected_edges


# ============================================================
# 13A. CORRELATE EXTRA EDGES WITH DUPLICATE GEOMETRY
# ============================================================

duplicate_groups = find_duplicate_lanelet_groups(lanelet_records)

duplicate_group_of = {
    member: group_id
    for group_id, members in enumerate(duplicate_groups, 1)
    for member in members
}

following_by_source = {}
previous_by_target = {}

for lanelet in loaded_map.laneletLayer:
    source_key = str(lanelet.attributes["source_lane_id"])

    targets = {
        str(target.attributes["source_lane_id"])
        for target in routing_graph.following(lanelet)
    }
    following_by_source[source_key] = targets

    for target_key in targets:
        previous_by_target.setdefault(target_key, set()).add(source_key)

geometry_only_edges = set()

for candidate in geometry_only_candidates:
    source = candidate["source"]
    target = candidate["target"]

    if (
        source.get("object_type") == "LANELET"
        and target.get("object_type") == "LANELET"
    ):
        geometry_only_edges.add((
            source_id_key(source["source_lane_id"]),
            source_id_key(target["source_lane_id"]),
        ))

extra_edge_details = []

for source_key, target_key in sorted(extra_edges):
    source_group_id = duplicate_group_of.get(source_key)
    target_group_id = duplicate_group_of.get(target_key)

    source_partners = (
        [
            member
            for member in duplicate_groups[source_group_id - 1]
            if member != source_key
        ]
        if source_group_id is not None
        else []
    )

    target_partners = (
        [
            member
            for member in duplicate_groups[target_group_id - 1]
            if member != target_key
        ]
        if target_group_id is not None
        else []
    )

    source_matches = [
        partner
        for partner in source_partners
        if target_key in following_by_source.get(partner, set())
    ]

    target_matches = [
        partner
        for partner in target_partners
        if source_key in previous_by_target.get(partner, set())
    ]

    in_geometry_only = (
        (source_key, target_key) in geometry_only_edges
    )
    duplicate_explained = bool(source_matches or target_matches)

    extra_edge_details.append({
        "source_lane_id": json.loads(source_key),
        "target_lane_id": json.loads(target_key),
        "in_geometry_only_candidates": in_geometry_only,
        "source_duplicate_group": source_group_id,
        "target_duplicate_group": target_group_id,
        "source_duplicate_matches": [
            json.loads(item) for item in source_matches
        ],
        "target_duplicate_matches": [
            json.loads(item) for item in target_matches
        ],
        "duplicate_explained": duplicate_explained,
    })

extra_edges_in_geometry_only = sum(
    item["in_geometry_only_candidates"]
    for item in extra_edge_details
)
explained_extra_edges = sum(
    item["duplicate_explained"]
    for item in extra_edge_details
)
unexplained_extra_edges = [
    item for item in extra_edge_details
    if not item["duplicate_explained"]
]
extra_edges_outside_geometry_only = [
    item for item in extra_edge_details
    if not item["in_geometry_only_candidates"]
]

print("\\n========== DUPLICATE GEOMETRY CORRELATION ==========")
print("Duplicate groups:", len(duplicate_groups))
print(
    "Duplicate members:",
    sum(len(group) for group in duplicate_groups),
)
print("Extra edges in geometry-only candidates:", extra_edges_in_geometry_only)
print("Duplicate-explained extra edges:", explained_extra_edges)
print("Unexplained extra edges:", len(unexplained_extra_edges))
print(
    "Extra edges outside geometry-only candidates:",
    len(extra_edges_outside_geometry_only),
)


print("\\n========== ROUTING EDGE COMPARISON ==========")
print("Expected Lanelet -> Lanelet edges:", len(expected_edges))
print("Actual following edges:", len(actual_edges))
print("Matched edges:", len(expected_edges & actual_edges))
print("Missing edges:", len(missing_edges))
print("Extra edges:", len(extra_edges))

if missing_edges:
    print("\n--- MISSING EDGES ---")
    for source, target in sorted(missing_edges):
        print(source, "->", target)

if extra_edges:
    print("\n--- EXTRA EDGES ---")
    for source, target in sorted(extra_edges):
        print(source, "->", target)


# ============================================================
# 14. FINAL VALIDATION
# ============================================================

checks = {
    "lanelet_count_matches_model":
        len(loaded_map.laneletLayer) == len(lanelet_records),
    "area_count_matches_model":
        len(loaded_map.areaLayer) == len(area_records),
    "source_lane_ids_preserved":
        len(loaded_lanelets) == len(lanelet_records),
    "source_area_ids_preserved":
        len(loaded_areas) == len(area_records),
    "geometry_round_trip_error_below_1mm":
        max_geometry_error < 0.001,
    "routing_graph_no_validity_errors":
        len(validity_errors) == 0,
    "all_authoritative_source_edges_matched":
        len(expected_edges) == len(source_edges)
        and len(missing_edges) == 0,
    "no_unexpected_following_edges":
        len(extra_edges) == 0,
    "all_extra_edges_in_geometry_only_candidates":
        len(extra_edges_outside_geometry_only) == 0,
    "all_extra_edges_duplicate_correlated":
        len(unexplained_extra_edges) == 0,
}

hard_check_exclusions = {
    "no_unexpected_following_edges",
    "all_extra_edges_in_geometry_only_candidates",
    "all_extra_edges_duplicate_correlated",
}
hard_checks = {
    name: passed
    for name, passed in checks.items()
    if name not in hard_check_exclusions
}

if all(checks.values()):
    final_status = "PASS"
elif (
    all(hard_checks.values())
    and len(extra_edges) > 0
    and checks["all_extra_edges_in_geometry_only_candidates"]
    and checks["all_extra_edges_duplicate_correlated"]
):
    final_status = "REVIEW_REQUIRED"
else:
    final_status = "FAIL"

matched_edges = len(expected_edges & actual_edges)

validation_report = {
    "metadata": {
        "schema_version": 1,
        "osm_file": str(OUTPUT_FILE),
        "model_file": str(MODEL_FILE),
        "topology_file": str(TOPOLOGY_FILE),
        "duplicate_geometry_tolerance_m": DUPLICATE_GEOMETRY_TOL,
    },
    "status": final_status,
    "summary": {
        "lanelet_count": len(loaded_map.laneletLayer),
        "area_count": len(loaded_map.areaLayer),
        "expected_lanelet_to_lanelet_edges": len(expected_edges),
        "actual_following_edges": len(actual_edges),
        "matched_edges": matched_edges,
        "missing_edges": len(missing_edges),
        "extra_edges": len(extra_edges),
        "geometry_only_lanelet_candidates": len(geometry_only_edges),
        "extra_edges_in_geometry_only_candidates": extra_edges_in_geometry_only,
        "duplicate_group_count": len(duplicate_groups),
        "duplicate_member_count": sum(
            len(group) for group in duplicate_groups
        ),
        "duplicate_explained_extra_edges": explained_extra_edges,
        "unexplained_extra_edges": len(unexplained_extra_edges),
        "extra_edges_outside_geometry_only": len(
            extra_edges_outside_geometry_only
        ),
        "geometry_point_count": geometry_point_count,
        "max_geometry_error_m": max_geometry_error,
        "routing_graph_validity_errors": len(validity_errors),
    },
    "checks": checks,
    "duplicate_groups": [
        [json.loads(member) for member in group]
        for group in duplicate_groups
    ],
    "extra_edge_details": extra_edge_details,
    "missing_edges": [
        {
            "source_lane_id": json.loads(source),
            "target_lane_id": json.loads(target),
        }
        for source, target in sorted(missing_edges)
    ],
}

REPORT_FILE = OUTPUT_DIR / "metadrive_lanelet2_export_validation_fine.json"
write_json_atomic(REPORT_FILE, validation_report)

print("\\n========== FINAL CHECKS ==========")

for name, passed in checks.items():
    print(f"[{'PASS' if passed else 'FAIL'}] {name}")

print("\\nOSM OUTPUT:", OUTPUT_FILE)
print("VALIDATION REPORT:", REPORT_FILE)
print("FINAL STATUS:", final_status)

if final_status == "FAIL":
    raise SystemExit(1)
