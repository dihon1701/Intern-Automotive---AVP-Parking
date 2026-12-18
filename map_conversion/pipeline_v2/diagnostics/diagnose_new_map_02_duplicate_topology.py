#!/usr/bin/env python3

import ast
import json
import math
from pathlib import Path

from lanelet2 import io as lanelet_io
from lanelet2 import projection, routing, traffic_rules


RUN = Path.home() / "metadrive_lanelet2_phase6_remediation" / "NEW_MAP_02"

MODEL_FILE = RUN / "metadrive_lanelet2_model_fine.json"
TOPOLOGY_FILE = RUN / "metadrive_lanelet2_authoritative_topology_fine.json"
OSM_FILE = RUN / "metadrive_lanelet2_candidate_fine.osm"

DUPLICATE_GEOMETRY_TOL = 1e-6


def source_id_key(source_id):
    return json.dumps(list(source_id), separators=(",", ":"))


def parse_source_id(value):
    if isinstance(value, str):
        return ast.literal_eval(value)
    return value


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


def display_id(key):
    return json.loads(key)


def print_ids(values):
    values = sorted(values)
    if not values:
        return "[]"
    return "[" + ", ".join(str(display_id(v)) for v in values) + "]"


def main():
    for path in (MODEL_FILE, TOPOLOGY_FILE, OSM_FILE):
        if not path.exists():
            raise FileNotFoundError(path)

    model = json.loads(MODEL_FILE.read_text())
    topology = json.loads(TOPOLOGY_FILE.read_text())

    records = model["lanelets"]
    groups = find_duplicate_lanelet_groups(records)

    print("=" * 100)
    print("NEW_MAP_02 DUPLICATE TOPOLOGY DIAGNOSTIC")
    print("=" * 100)

    print("Model Lanelets:", len(records))
    print("Duplicate groups:", len(groups))
    print("Duplicate members:", sum(map(len, groups)))

    # --------------------------------------------------------
    # Authoritative topology
    # --------------------------------------------------------

    auth_edges = set()

    for edge in topology["lanelet_to_lanelet"]:
        source = source_id_key(edge["source"]["source_lane_id"])
        target = source_id_key(edge["target"]["source_lane_id"])
        auth_edges.add((source, target))

    auth_succ = {}
    auth_pred = {}

    for source, target in auth_edges:
        auth_succ.setdefault(source, set()).add(target)
        auth_pred.setdefault(target, set()).add(source)

    # --------------------------------------------------------
    # Reload OSM and build RoutingGraph
    # --------------------------------------------------------

    origin = lanelet_io.Origin(0.0, 0.0, 0.0)
    projector = projection.LocalCartesianProjector(origin)

    loaded_map = lanelet_io.load(str(OSM_FILE), projector)

    rules = traffic_rules.create("de", "vehicle")
    graph = routing.RoutingGraph(loaded_map, rules)

    validity_errors = graph.checkValidity(False) or []

    lanelets = {}

    for lanelet in loaded_map.laneletLayer:
        key = source_id_key(
            parse_source_id(lanelet.attributes["source_lane_id"])
        )
        if key in lanelets:
            raise RuntimeError(f"Duplicate source_lane_id in OSM: {key}")
        lanelets[key] = lanelet

    actual_succ = {source: set() for source in lanelets}
    actual_pred = {source: set() for source in lanelets}
    actual_edges = set()

    for source, lanelet in lanelets.items():

        for target_lanelet in graph.following(lanelet):
            target = source_id_key(
                parse_source_id(
                    target_lanelet.attributes["source_lane_id"]
                )
            )
            actual_succ[source].add(target)
            actual_pred.setdefault(target, set()).add(source)
            actual_edges.add((source, target))

    extra_edges = actual_edges - auth_edges
    missing_edges = auth_edges - actual_edges


    # --------------------------------------------------------
    # Duplicate OSM identity audit
    # --------------------------------------------------------

    affected_members = set()

    for source, target in extra_edges:
        affected_members.add(source)
        affected_members.add(target)

    print("\n" + "=" * 100)
    print("DUPLICATE OSM WAY / POINT IDENTITY AUDIT")
    print("=" * 100)

    def boundary_info(boundary):
        points = list(boundary)

        return {
            "way_id": str(boundary.id),
            "point_ids": [str(p.id) for p in points],
            "start": (
                round(points[0].x, 6),
                round(points[0].y, 6),
            ) if points else None,
            "end": (
                round(points[-1].x, 6),
                round(points[-1].y, 6),
            ) if points else None,
        }

    for group_index, group in enumerate(groups, 1):
        if not (set(group) & affected_members):
            continue

        print("\n" + "-" * 100)
        print(f"AFFECTED DUPLICATE GROUP {group_index}")
        print("-" * 100)

        infos = {}

        for member in group:
            lanelet = lanelets[member]

            left = boundary_info(lanelet.leftBound)
            right = boundary_info(lanelet.rightBound)

            infos[member] = {
                "left": left,
                "right": right,
            }

            print("\nMEMBER:", display_id(member))

            print("  LEFT WAY ID:", left["way_id"])
            print("  LEFT POINT IDs:", left["point_ids"])
            print("  LEFT START:", left["start"])
            print("  LEFT END:", left["end"])

            print("  RIGHT WAY ID:", right["way_id"])
            print("  RIGHT POINT IDs:", right["point_ids"])
            print("  RIGHT START:", right["start"])
            print("  RIGHT END:", right["end"])

        if len(group) == 2:
            a = infos[group[0]]
            b = infos[group[1]]

            print("\nIDENTITY COMPARISON:")

            print(
                "  Same LEFT Way ID:",
                a["left"]["way_id"] == b["left"]["way_id"],
            )
            print(
                "  Same RIGHT Way ID:",
                a["right"]["way_id"] == b["right"]["way_id"],
            )

            print(
                "  Same LEFT Point ID sequence:",
                a["left"]["point_ids"] == b["left"]["point_ids"],
            )
            print(
                "  Same RIGHT Point ID sequence:",
                a["right"]["point_ids"] == b["right"]["point_ids"],
            )

            print(
                "  Same LEFT Point IDs reversed:",
                a["left"]["point_ids"] == list(reversed(b["left"]["point_ids"])),
            )
            print(
                "  Same RIGHT Point IDs reversed:",
                a["right"]["point_ids"] == list(reversed(b["right"]["point_ids"])),
            )

            print(
                "  Swapped Way IDs:",
                a["left"]["way_id"] == b["right"]["way_id"]
                and a["right"]["way_id"] == b["left"]["way_id"],
            )


    print("\n========== GRAPH SUMMARY ==========")
    print("Reloaded Lanelets:", len(lanelets))
    print("RoutingGraph validity errors:", len(validity_errors))
    print("Authoritative edges:", len(auth_edges))
    print("RoutingGraph following edges:", len(actual_edges))
    print("Extra edges:", len(extra_edges))
    print("Missing authoritative edges:", len(missing_edges))

    # --------------------------------------------------------
    # Duplicate groups: member-level adjacency
    # --------------------------------------------------------

    group_of = {
        member: group_index
        for group_index, group in enumerate(groups, 1)
        for member in group
    }

    for group_index, group in enumerate(groups, 1):
        group_set = set(group)

        print("\n" + "=" * 100)
        print(f"DUPLICATE GROUP {group_index}")
        print("=" * 100)

        for member in group:
            if member not in lanelets:
                print("ERROR: member missing from reloaded OSM:", display_id(member))
                continue

            a_succ = auth_succ.get(member, set())
            a_pred = auth_pred.get(member, set())

            r_succ = actual_succ.get(member, set())
            r_pred = actual_pred.get(member, set())

            extra_succ = r_succ - a_succ
            extra_pred = r_pred - a_pred

            print("\nMEMBER:", display_id(member))
            print("  Authoritative predecessors:", print_ids(a_pred))
            print("  Authoritative successors:  ", print_ids(a_succ))
            print("  RoutingGraph predecessors:  ", print_ids(r_pred))
            print("  RoutingGraph successors:    ", print_ids(r_succ))
            print("  Extra predecessors:         ", print_ids(extra_pred))
            print("  Extra successors:           ", print_ids(extra_succ))

            print(
                "  Extra edges within same duplicate group:",
                sum(1 for x in extra_succ if x in group_set),
            )

    # --------------------------------------------------------
    # Extra-edge classification
    # --------------------------------------------------------

    print("\n" + "=" * 100)
    print("ALL EXTRA EDGES")
    print("=" * 100)

    for index, (source, target) in enumerate(sorted(extra_edges), 1):
        source_group = group_of.get(source)
        target_group = group_of.get(target)

        if source_group is not None and source_group == target_group:
            relation = "WITHIN_SAME_DUPLICATE_GROUP"
        elif source_group is not None and target_group is not None:
            relation = "BETWEEN_DUPLICATE_GROUPS"
        elif source_group is not None:
            relation = "DUPLICATE_SOURCE_TO_EXTERNAL_TARGET"
        elif target_group is not None:
            relation = "EXTERNAL_SOURCE_TO_DUPLICATE_TARGET"
        else:
            relation = "NO_DUPLICATE_ENDPOINT"

        print(f"\nEXTRA {index}")
        print("  Source:", display_id(source))
        print("  Target:", display_id(target))
        print("  Source group:", source_group)
        print("  Target group:", target_group)
        print("  Classification:", relation)

    # --------------------------------------------------------
    # Missing edges
    # --------------------------------------------------------

    print("\n" + "=" * 100)
    print("MISSING AUTHORITATIVE EDGES")
    print("=" * 100)

    for source, target in sorted(missing_edges):
        print(display_id(source), "->", display_id(target))

    print("\n========== FINAL CHECKS ==========")
    print("Expected duplicate groups = 16:", len(groups) == 16)
    print("Expected duplicate members = 32:", sum(map(len, groups)) == 32)
    print("Expected RoutingGraph edges = 90:", len(actual_edges) == 90)
    print("Expected extra edges = 16:", len(extra_edges) == 16)
    print("No missing authoritative edges:", len(missing_edges) == 0)
    print("No RoutingGraph validity errors:", len(validity_errors) == 0)

    print("\nDIAGNOSTIC COMPLETE — NO INPUT FILES MODIFIED")


if __name__ == "__main__":
    main()
