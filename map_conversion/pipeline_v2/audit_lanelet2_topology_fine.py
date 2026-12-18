#!/usr/bin/env python3

import json
import math
import sys
from pathlib import Path

import lanelet2
import lanelet2.io as lanelet_io
import lanelet2.projection as projection
import lanelet2.routing as routing
import lanelet2.traffic_rules as traffic_rules


# ============================================================
# 1. CONFIGURATION
# ============================================================

GEOMETRY_TOL = 1e-3
POLYGON_EPS = 1e-12

REQUIRED_FILES = {
    "model": "metadrive_lanelet2_model_fine.json",
    "topology": "metadrive_lanelet2_topology_candidates_fine.json",
    "manifest": "metadrive_lanelet2_authoritative_topology_fine.json",
    "osm": "metadrive_lanelet2_candidate_fine.osm",
}


# ============================================================
# 2. GENERAL HELPERS
# ============================================================

def require(condition, message):
    if not condition:
        raise ValueError(message)


def source_id_key(source_id):
    require(
        isinstance(source_id, (list, tuple))
        and len(source_id) == 3,
        f"Invalid source_lane_id: {source_id}",
    )
    require(
        isinstance(source_id[2], int)
        and not isinstance(source_id[2], bool),
        f"Invalid source_lane_id index: {source_id}",
    )
    return json.dumps(list(source_id), separators=(",", ":"))


def xy_distance(a, b):
    return math.hypot(
        float(a[0]) - float(b[0]),
        float(a[1]) - float(b[1]),
    )


def point_xy(point):
    return (float(point.x), float(point.y))


def signed_area(points):
    total = 0.0
    for i, p in enumerate(points):
        q = points[(i + 1) % len(points)]
        total += p[0] * q[1] - q[0] * p[1]
    return 0.5 * total


# ============================================================
# 3. POLYGON NORMALIZATION AND VALIDITY
# ============================================================

def normalize_ring(points):
    """Remove consecutive duplicates and duplicated closing point."""
    result = []

    for point in points:
        p = (float(point[0]), float(point[1]))

        if not result or p != result[-1]:
            result.append(p)

    if len(result) > 1 and result[0] == result[-1]:
        result.pop()

    return result


def orientation(a, b, c):
    return (
        (b[0] - a[0]) * (c[1] - a[1])
        - (b[1] - a[1]) * (c[0] - a[0])
    )


def on_segment(a, b, p):
    return (
        min(a[0], b[0]) - POLYGON_EPS
        <= p[0]
        <= max(a[0], b[0]) + POLYGON_EPS
        and
        min(a[1], b[1]) - POLYGON_EPS
        <= p[1]
        <= max(a[1], b[1]) + POLYGON_EPS
    )


def segments_intersect(a, b, c, d):
    o1 = orientation(a, b, c)
    o2 = orientation(a, b, d)
    o3 = orientation(c, d, a)
    o4 = orientation(c, d, b)

    if (
        ((o1 > POLYGON_EPS and o2 < -POLYGON_EPS)
         or (o1 < -POLYGON_EPS and o2 > POLYGON_EPS))
        and
        ((o3 > POLYGON_EPS and o4 < -POLYGON_EPS)
         or (o3 < -POLYGON_EPS and o4 > POLYGON_EPS))
    ):
        return True

    if abs(o1) <= POLYGON_EPS and on_segment(a, b, c):
        return True
    if abs(o2) <= POLYGON_EPS and on_segment(a, b, d):
        return True
    if abs(o3) <= POLYGON_EPS and on_segment(c, d, a):
        return True
    if abs(o4) <= POLYGON_EPS and on_segment(c, d, b):
        return True

    return False


def polygon_validity(points):
    """Check basic simple-ring validity without external geometry libraries."""
    n = len(points)

    if n < 3:
        return False, "fewer_than_3_vertices"

    if len(set(points)) != n:
        return False, "duplicate_vertices"

    if abs(signed_area(points)) <= POLYGON_EPS:
        return False, "zero_area"

    for i in range(n):
        a = points[i]
        b = points[(i + 1) % n]

        if xy_distance(a, b) <= POLYGON_EPS:
            return False, "zero_length_edge"

        for j in range(i + 1, n):
            # Adjacent edges share a legitimate endpoint.
            if j == i:
                continue
            if j == (i + 1) % n:
                continue
            if i == (j + 1) % n:
                continue

            c = points[j]
            d = points[(j + 1) % n]

            if segments_intersect(a, b, c, d):
                return False, f"self_intersection_edges_{i}_{j}"

    return True, "valid_simple_ring"


def cyclic_coordinate_error(expected, actual):
    """Find minimum max-coordinate error over cyclic shifts and directions."""
    if len(expected) != len(actual) or not expected:
        return math.inf, None, None

    best_error = math.inf
    best_reverse = None
    best_offset = None
    n = len(expected)

    for reverse in (False, True):
        sequence = list(reversed(actual)) if reverse else actual

        for offset in range(n):
            rotated = sequence[offset:] + sequence[:offset]

            error = max(
                xy_distance(a, b)
                for a, b in zip(expected, rotated)
            )

            if error < best_error:
                best_error = error
                best_reverse = reverse
                best_offset = offset

    return best_error, best_reverse, best_offset


# ============================================================
# 4. INPUT LOADING
# ============================================================

def load_inputs(run_dir):
    paths = {
        key: run_dir / filename
        for key, filename in REQUIRED_FILES.items()
    }

    for key, path in paths.items():
        require(path.is_file(), f"Missing {key} input: {path}")

    model = json.loads(paths["model"].read_text())
    topology = json.loads(paths["topology"].read_text())
    manifest = json.loads(paths["manifest"].read_text())

    for key in ("lanelets", "areas"):
        require(isinstance(model.get(key), list), f"Invalid model.{key}")

    for key in (
        "lanelet_to_lanelet",
        "lanelet_to_area",
        "area_to_lanelet",
        "geometry_only_candidates",
        "unmapped_edges",
    ):
        require(
            isinstance(topology.get(key), list),
            f"Invalid topology.{key}",
        )

    for key in (
        "lanelet_to_lanelet",
        "lanelet_to_area",
        "area_to_lanelet",
    ):
        require(
            isinstance(manifest.get(key), list),
            f"Invalid manifest.{key}",
        )

    return paths, model, topology, manifest


# ============================================================
# 5. RELOAD OSM AND BUILD ID MAPS
# ============================================================

def reload_osm(osm_path):
    origin = lanelet_io.Origin(0.0, 0.0, 0.0)
    projector = projection.LocalCartesianProjector(origin)

    loaded_map = lanelet2.io.load(
        str(osm_path),
        projector,
    )

    lanelets = {}
    areas = {}

    for lanelet in loaded_map.laneletLayer:
        key = str(lanelet.attributes["source_lane_id"])

        require(
            key not in lanelets,
            f"Duplicate reloaded Lanelet source ID: {key}",
        )
        lanelets[key] = lanelet

    for area in loaded_map.areaLayer:
        key = str(area.attributes["source_area_id"])

        require(
            key not in areas,
            f"Duplicate reloaded Area source ID: {key}",
        )
        areas[key] = area

    return loaded_map, lanelets, areas


# ============================================================
# 6. OBJECT IDENTITY AUDIT
# ============================================================

def audit_object_identity(model, loaded_map, lanelets, areas):
    expected_lanelets = {
        source_id_key(record["source_lane_id"])
        for record in model["lanelets"]
    }

    expected_areas = {
        str(record["area_id"])
        for record in model["areas"]
    }

    require(
        len(expected_lanelets) == len(model["lanelets"]),
        "Duplicate Lanelet IDs in model",
    )
    require(
        len(expected_areas) == len(model["areas"]),
        "Duplicate Area IDs in model",
    )

    actual_lanelets = set(lanelets)
    actual_areas = set(areas)

    return {
        "model_lanelet_count": len(model["lanelets"]),
        "reloaded_lanelet_count": len(loaded_map.laneletLayer),
        "model_area_count": len(model["areas"]),
        "reloaded_area_count": len(loaded_map.areaLayer),
        "lanelet_ids_match": expected_lanelets == actual_lanelets,
        "area_ids_match": expected_areas == actual_areas,
        "lanelet_ids_missing": sorted(expected_lanelets - actual_lanelets),
        "lanelet_ids_extra": sorted(actual_lanelets - expected_lanelets),
        "area_ids_missing": sorted(expected_areas - actual_areas),
        "area_ids_extra": sorted(actual_areas - expected_areas),
    }


# ============================================================
# 7. LANELET GEOMETRY AUDIT
# ============================================================

def audit_lanelet_geometry(model, lanelets):
    max_error = 0.0
    point_count = 0
    point_count_mismatches = []

    for record in model["lanelets"]:
        key = source_id_key(record["source_lane_id"])
        lanelet = lanelets[key]

        for name, actual_bound in (
            ("left_boundary", list(lanelet.leftBound)),
            ("right_boundary", list(lanelet.rightBound)),
        ):
            expected = record[name]

            if len(expected) != len(actual_bound):
                point_count_mismatches.append({
                    "source_lane_id": json.loads(key),
                    "boundary": name,
                    "expected_points": len(expected),
                    "actual_points": len(actual_bound),
                })
                continue

            for expected_point, actual_point in zip(
                expected, actual_bound
            ):
                error = xy_distance(
                    expected_point,
                    point_xy(actual_point),
                )
                max_error = max(max_error, error)
                point_count += 1

    return {
        "compared_points": point_count,
        "max_coordinate_error_m": max_error,
        "tolerance_m": GEOMETRY_TOL,
        "point_count_mismatches": point_count_mismatches,
        "passed": (
            not point_count_mismatches
            and max_error < GEOMETRY_TOL
        ),
    }


# ============================================================
# 8. AREA GEOMETRY AUDIT
# ============================================================

def audit_area_geometry(model, areas):
    results = []

    for record in model["areas"]:
        area_id = str(record["area_id"])
        area = areas[area_id]

        expected = normalize_ring(record["polygon"])

        outer_bounds = list(area.outerBound)
        inner_bounds = list(area.innerBounds)

        outer_points = [
            point_xy(point)
            for point in list(outer_bounds[0])
        ] if len(outer_bounds) == 1 else []

        closed = (
            len(outer_points) >= 2
            and outer_points[0] == outer_points[-1]
        )

        actual = normalize_ring(outer_points)

        valid, validity_reason = polygon_validity(actual)

        coordinate_error, reverse, offset = (
            cyclic_coordinate_error(expected, actual)
        )

        expected_area = abs(signed_area(expected))
        actual_area = abs(signed_area(actual))

        results.append({
            "area_id": area_id,
            "outer_boundary_count": len(outer_bounds),
            "inner_boundary_count": len(inner_bounds),
            "expected_vertex_count": len(expected),
            "reloaded_raw_point_count": len(outer_points),
            "normalized_vertex_count": len(actual),
            "ring_closed": closed,
            "polygon_valid": valid,
            "polygon_validity_reason": validity_reason,
            "matched_reverse": reverse,
            "matched_offset": offset,
            "max_coordinate_error_m": coordinate_error,
            "absolute_area_difference_m2": abs(
                expected_area - actual_area
            ),
            "passed": (
                len(outer_bounds) == 1
                and len(inner_bounds) == 0
                and closed
                and valid
                and coordinate_error < GEOMETRY_TOL
            ),
        })

    return results


# ============================================================

# ============================================================
# 9. DUPLICATE LANELET GEOMETRY AND L->L ROUTING AUDIT
# ============================================================

DUPLICATE_GEOMETRY_TOL = 1e-6


def same_boundary(a, b):
    if len(a) != len(b):
        return False

    def close_pairs(pairs):
        return all(
            math.hypot(
                float(p1[0]) - float(p2[0]),
                float(p1[1]) - float(p2[1]),
            ) <= DUPLICATE_GEOMETRY_TOL
            for p1, p2 in pairs
        )

    forward = close_pairs(zip(a, b))
    reverse = close_pairs(zip(a, reversed(b)))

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
        key = source_id_key(record["source_lane_id"])
        components.setdefault(find(index), []).append(key)

    groups = [
        sorted(members)
        for members in components.values()
        if len(members) > 1
    ]

    groups.sort(key=lambda members: members[0])
    return groups


def audit_lanelet_to_lanelet(
    loaded_map,
    model,
    topology,
    manifest,
):
    rules = traffic_rules.create("de", "vehicle")

    routing_graph = routing.RoutingGraph(
        loaded_map,
        rules,
    )

    validity_errors = routing_graph.checkValidity(False)

    if validity_errors is None:
        validity_errors = []

    # Actual L->L edges from the reloaded OSM RoutingGraph.
    actual_edges = set()
    following_by_source = {}
    previous_by_target = {}

    for lanelet in loaded_map.laneletLayer:
        source_key = str(
            lanelet.attributes["source_lane_id"]
        )

        targets = set()

        for target in routing_graph.following(lanelet):
            target_key = str(
                target.attributes["source_lane_id"]
            )

            targets.add(target_key)
            actual_edges.add((source_key, target_key))

            previous_by_target.setdefault(
                target_key, set()
            ).add(source_key)

        following_by_source[source_key] = targets

    # Expected L->L edges from the authoritative manifest.
    expected_edges = set()

    for edge in manifest["lanelet_to_lanelet"]:
        source_key = source_id_key(
            edge["source"]["source_lane_id"]
        )
        target_key = source_id_key(
            edge["target"]["source_lane_id"]
        )

        expected_edges.add((source_key, target_key))

    missing_edges = expected_edges - actual_edges
    extra_edges = actual_edges - expected_edges
    matched_edges = expected_edges & actual_edges

    # Geometry-only candidates: only LANELET -> LANELET.
    geometry_only_edges = set()

    for candidate in topology["geometry_only_candidates"]:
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

    # Duplicate groups use model geometry, independently of exporter.
    duplicate_groups = find_duplicate_lanelet_groups(
        model["lanelets"]
    )

    duplicate_group_of = {
        member: group_id
        for group_id, members in enumerate(
            duplicate_groups, 1
        )
        for member in members
    }

    extra_edge_details = []

    for source_key, target_key in sorted(extra_edges):
        source_group_id = duplicate_group_of.get(source_key)
        target_group_id = duplicate_group_of.get(target_key)

        source_partners = (
            [
                member
                for member in duplicate_groups[
                    source_group_id - 1
                ]
                if member != source_key
            ]
            if source_group_id is not None
            else []
        )

        target_partners = (
            [
                member
                for member in duplicate_groups[
                    target_group_id - 1
                ]
                if member != target_key
            ]
            if target_group_id is not None
            else []
        )

        source_matches = [
            partner
            for partner in source_partners
            if target_key in following_by_source.get(
                partner, set()
            )
        ]

        target_matches = [
            partner
            for partner in target_partners
            if source_key in previous_by_target.get(
                partner, set()
            )
        ]

        in_geometry_only = (
            (source_key, target_key) in geometry_only_edges
        )

        duplicate_explained = bool(
            source_matches or target_matches
        )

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

    extra_in_geometry_only = sum(
        item["in_geometry_only_candidates"]
        for item in extra_edge_details
    )

    explained_extra = sum(
        item["duplicate_explained"]
        for item in extra_edge_details
    )

    unexplained_extra = [
        item
        for item in extra_edge_details
        if not item["duplicate_explained"]
    ]

    extra_outside_geometry_only = [
        item
        for item in extra_edge_details
        if not item["in_geometry_only_candidates"]
    ]

    duplicate_member_count = sum(
        len(group) for group in duplicate_groups
    )

    # Hard failures.
    hard_checks = {
        "routing_graph_valid": len(validity_errors) == 0,
        "no_missing_authoritative_edges": len(missing_edges) == 0,
        "all_extras_in_geometry_only_candidates":
            len(extra_outside_geometry_only) == 0,
        "all_extras_duplicate_explained":
            len(unexplained_extra) == 0,
    }

    hard_checks_pass = all(hard_checks.values())

    if not hard_checks_pass:
        status = "FAIL"
    elif extra_edges:
        status = "REVIEW_REQUIRED"
    else:
        status = "PASS"

    return {
        "status": status,
        "hard_checks_pass": hard_checks_pass,
        "hard_checks": hard_checks,
        "routing_graph_validity": {
            "error_count": len(validity_errors),
            "errors": [str(item) for item in validity_errors],
        },
        "edge_counts": {
            "expected_authoritative_edges": len(expected_edges),
            "actual_following_edges": len(actual_edges),
            "matched_edges": len(matched_edges),
            "missing_edges": len(missing_edges),
            "extra_edges": len(extra_edges),
            "geometry_only_candidate_edges": len(
                geometry_only_edges
            ),
            "extra_edges_in_geometry_only_candidates":
                extra_in_geometry_only,
            "extra_edges_outside_geometry_only_candidates":
                len(extra_outside_geometry_only),
        },
        "duplicate_geometry": {
            "tolerance_m": DUPLICATE_GEOMETRY_TOL,
            "group_count": len(duplicate_groups),
            "member_count": duplicate_member_count,
            "groups": [
                [json.loads(member) for member in group]
                for group in duplicate_groups
            ],
        },
        "extra_edge_correlation": {
            "duplicate_explained_count": explained_extra,
            "unexplained_count": len(unexplained_extra),
            "details": extra_edge_details,
        },
        "missing_edge_details": [
            {
                "source_lane_id": json.loads(source),
                "target_lane_id": json.loads(target),
            }
            for source, target in sorted(missing_edges)
        ],
    }



# 9. MAIN
# ============================================================


# ============================================================
# 10. LANELET <-> AREA ACCESS GEOMETRY AUDIT
# ============================================================

AREA_ACCESS_TOL = 1e-3


def point_to_segment_distance(point, start, end):
    px, py = point
    ax, ay = start
    bx, by = end

    dx = bx - ax
    dy = by - ay
    length_sq = dx * dx + dy * dy

    if length_sq == 0.0:
        return math.hypot(px - ax, py - ay)

    t = (
        (px - ax) * dx + (py - ay) * dy
    ) / length_sq

    t = max(0.0, min(1.0, t))

    nearest_x = ax + t * dx
    nearest_y = ay + t * dy

    return math.hypot(
        px - nearest_x,
        py - nearest_y,
    )


def point_to_ring_distance(point, ring):
    if len(ring) < 2:
        raise ValueError("Area outer boundary has fewer than 2 points")

    distances = []

    for index in range(len(ring)):
        start = ring[index]
        end = ring[(index + 1) % len(ring)]

        distances.append(
            point_to_segment_distance(point, start, end)
        )

    return min(distances)


def audit_area_access(manifest, lanelets, areas):
    results = []

    relation_specs = (
        (
            "lanelet_to_area",
            "LANELET_TO_AREA",
            "last",
        ),
        (
            "area_to_lanelet",
            "AREA_TO_LANELET",
            "first",
        ),
    )

    for manifest_key, relationship, endpoint_name in relation_specs:
        edges = manifest[manifest_key]

        for edge in edges:
            source = edge["source"]
            target = edge["target"]

            if relationship == "LANELET_TO_AREA":
                lanelet_id = source_id_key(
                    source["source_lane_id"]
                )
                area_id = str(target["area_id"])
            else:
                lanelet_id = source_id_key(
                    target["source_lane_id"]
                )
                area_id = str(source["area_id"])

            result = {
                "edge_id": edge.get("edge_id"),
                "relationship": relationship,
                "lanelet_source_id": json.loads(lanelet_id),
                "area_id": area_id,
                "endpoint": endpoint_name,
                "passed": False,
            }

            if lanelet_id not in lanelets:
                result["error"] = "LANELET_NOT_FOUND"
                results.append(result)
                continue

            if area_id not in areas:
                result["error"] = "AREA_NOT_FOUND"
                results.append(result)
                continue

            lanelet = lanelets[lanelet_id]
            area = areas[area_id]

            outer_bounds = list(area.outerBound)
            inner_bounds = list(area.innerBounds)

            if len(outer_bounds) != 1:
                result["error"] = "INVALID_OUTER_BOUNDARY_COUNT"
                result["outer_boundary_count"] = len(outer_bounds)
                results.append(result)
                continue

            if len(inner_bounds) != 0:
                result["error"] = "UNEXPECTED_INNER_BOUNDARY"
                result["inner_boundary_count"] = len(inner_bounds)
                results.append(result)
                continue

            centerline = list(lanelet.centerline)

            if len(centerline) < 2:
                result["error"] = "INVALID_LANELET_CENTERLINE"
                result["centerline_point_count"] = len(centerline)
                results.append(result)
                continue

            endpoint_object = (
                centerline[-1]
                if endpoint_name == "last"
                else centerline[0]
            )

            endpoint = point_xy(endpoint_object)

            ring = [
                point_xy(point)
                for point in list(outer_bounds[0])
            ]

            distance = point_to_ring_distance(
                endpoint,
                ring,
            )

            passed = distance <= AREA_ACCESS_TOL

            result.update({
                "endpoint_xy": list(endpoint),
                "outer_boundary_point_count": len(ring),
                "endpoint_to_outer_boundary_distance_m": distance,
                "tolerance_m": AREA_ACCESS_TOL,
                "passed": passed,
            })

            if not passed:
                result["error"] = "ENDPOINT_OUTSIDE_TOLERANCE"

            results.append(result)

    expected_l_to_a = len(manifest["lanelet_to_area"])
    expected_a_to_l = len(manifest["area_to_lanelet"])

    actual_l_to_a = sum(
        item["relationship"] == "LANELET_TO_AREA"
        for item in results
    )
    actual_a_to_l = sum(
        item["relationship"] == "AREA_TO_LANELET"
        for item in results
    )

    l_to_a_results = [
        item for item in results
        if item["relationship"] == "LANELET_TO_AREA"
    ]

    a_to_l_results = [
        item for item in results
        if item["relationship"] == "AREA_TO_LANELET"
    ]

    l_to_a_pass = (
        actual_l_to_a == expected_l_to_a
        and all(item["passed"] for item in l_to_a_results)
    )

    a_to_l_pass = (
        actual_a_to_l == expected_a_to_l
        and all(item["passed"] for item in a_to_l_results)
    )

    return {
        "status": (
            "PASS"
            if l_to_a_pass and a_to_l_pass
            else "FAIL"
        ),
        "tolerance_m": AREA_ACCESS_TOL,
        "lanelet_to_area": {
            "expected_count": expected_l_to_a,
            "audited_count": actual_l_to_a,
            "passed_count": sum(
                item["passed"] for item in l_to_a_results
            ),
            "passed": l_to_a_pass,
            "details": l_to_a_results,
        },
        "area_to_lanelet": {
            "expected_count": expected_a_to_l,
            "audited_count": actual_a_to_l,
            "passed_count": sum(
                item["passed"] for item in a_to_l_results
            ),
            "passed": a_to_l_pass,
            "details": a_to_l_results,
        },
    }



def main():
    if len(sys.argv) != 2:
        raise SystemExit(
            "Usage: python3 audit_lanelet2_topology_fine.py RUN_DIR"
        )

    run_dir = Path(sys.argv[1]).expanduser().resolve()

    paths, model, topology, manifest = load_inputs(run_dir)

    loaded_map, lanelets, areas = reload_osm(paths["osm"])

    identity = audit_object_identity(
        model, loaded_map, lanelets, areas
    )

    lanelet_geometry = audit_lanelet_geometry(
        model, lanelets
    )

    area_geometry = audit_area_geometry(
        model, areas
    )

    area_geometry_pass = all(
        item["passed"] for item in area_geometry
    )

    identity_pass = (
        identity["lanelet_ids_match"]
        and identity["area_ids_match"]
        and identity["model_lanelet_count"]
            == identity["reloaded_lanelet_count"]
        and identity["model_area_count"]
            == identity["reloaded_area_count"]
    )

    lanelet_topology = audit_lanelet_to_lanelet(
        loaded_map,
        model,
        topology,
        manifest,
    )

    area_access = audit_area_access(
        manifest,
        lanelets,
        areas,
    )

    geometry_pass = (
        identity_pass
        and lanelet_geometry["passed"]
        and area_geometry_pass
    )

    if (
        not geometry_pass
        or lanelet_topology["status"] == "FAIL"
        or area_access["status"] == "FAIL"
    ):
        overall_status = "FAIL"
    elif lanelet_topology["status"] == "REVIEW_REQUIRED":
        overall_status = "REVIEW_REQUIRED"
    else:
        overall_status = "PASS"

    report = {
        "metadata": {
            "audit_version": 2,
            "run_directory": str(run_dir),
            "osm_file": str(paths["osm"]),
            "geometry_tolerance_m": GEOMETRY_TOL,
            "duplicate_geometry_tolerance_m":
                DUPLICATE_GEOMETRY_TOL,
        },
        "scope": {
            "object_identity": True,
            "lanelet_geometry": True,
            "area_geometry": True,
            "lanelet_to_lanelet_topology": True,
            "lanelet_to_area_access": True,
            "area_to_lanelet_access": True,
        },
        "object_identity": identity,
        "lanelet_geometry": lanelet_geometry,
        "area_geometry": area_geometry,
        "lanelet_to_lanelet_topology": lanelet_topology,
        "area_access_geometry": area_access,
        "summary": {
            "lanelet_count": len(lanelets),
            "area_count": len(areas),
            "object_identity_pass": identity_pass,
            "lanelet_geometry_pass": lanelet_geometry["passed"],
            "area_geometry_pass": area_geometry_pass,
            "lanelet_to_lanelet_status":
                lanelet_topology["status"],
            "lanelet_to_area_pass":
                area_access["lanelet_to_area"]["passed"],
            "area_to_lanelet_pass":
                area_access["area_to_lanelet"]["passed"],
            "area_access_pass":
                area_access["status"] == "PASS",
            "geometry_audit_pass": geometry_pass,
        },
        "status": overall_status,
    }

    output = run_dir / (
        "metadrive_independent_area_access_audit_fine.json"
    )

    require(
        not output.exists(),
        f"Refusing to overwrite existing report: {output}",
    )

    output.write_text(
        json.dumps(report, indent=2) + "\n"
    )

    print("========== INDEPENDENT TOPOLOGY AUDIT ==========")
    print("Overall status:", overall_status)
    print("Object identity:", identity_pass)
    print(
        "Lanelet geometry:",
        lanelet_geometry["passed"],
        "| max error:",
        lanelet_geometry["max_coordinate_error_m"],
        "m",
    )
    print("Area geometry:", area_geometry_pass)

    print("\n========== L->AREA / AREA->L ACCESS AUDIT ==========")
    print("Area access status:", area_access["status"])

    for key in ("lanelet_to_area", "area_to_lanelet"):
        item = area_access[key]
        print(
            key,
            "| passed:",
            item["passed_count"],
            "/",
            item["expected_count"],
            "| status:",
            "PASS" if item["passed"] else "FAIL",
        )

        for detail in item["details"]:
            print(
                "  edge:",
                detail["edge_id"],
                "| area:",
                detail["area_id"],
                "| distance:",
                detail.get(
                    "endpoint_to_outer_boundary_distance_m",
                    "N/A",
                ),
                "| passed:",
                detail["passed"],
            )

    print("\n========== L->L ROUTINGGRAPH AUDIT ==========")
    print("L->L status:", lanelet_topology["status"])

    for key, value in lanelet_topology["edge_counts"].items():
        print(f"{key}: {value}")

    print(
        "RoutingGraph validity errors:",
        lanelet_topology["routing_graph_validity"]["error_count"],
    )

    duplicate = lanelet_topology["duplicate_geometry"]
    correlation = lanelet_topology["extra_edge_correlation"]

    print("\n========== DUPLICATE GEOMETRY CORRELATION ==========")
    print("Duplicate groups:", duplicate["group_count"])
    print("Duplicate members:", duplicate["member_count"])
    print(
        "Duplicate-explained extras:",
        correlation["duplicate_explained_count"],
    )
    print(
        "Unexplained extras:",
        correlation["unexplained_count"],
    )

    print("\nArea geometry details:")
    for item in area_geometry:
        print(
            item["area_id"],
            "| PASS:", item["passed"],
            "| vertices:", item["normalized_vertex_count"],
            "| max error:", item["max_coordinate_error_m"],
            "m",
            "| polygon:", item["polygon_validity_reason"],
        )

    print("\nReport:", output)


if __name__ == "__main__":
    main()
