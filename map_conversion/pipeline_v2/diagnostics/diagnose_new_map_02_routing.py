#!/usr/bin/env python3

import json
from pathlib import Path

import lanelet2
import lanelet2.io as lanelet_io
import lanelet2.projection as projection
import lanelet2.routing as routing
import lanelet2.traffic_rules as traffic_rules


RUN = Path.home() / "metadrive_lanelet2_phase6_remediation/NEW_MAP_02"
TOL = 1e-6

MODEL_FILE = RUN / "metadrive_lanelet2_model_fine.json"
MANIFEST_FILE = RUN / "metadrive_lanelet2_authoritative_topology_fine.json"
OSM_FILE = RUN / "metadrive_lanelet2_candidate_fine.osm"


def key(source_id):
    return json.dumps(list(source_id), separators=(",", ":"))


def xy_sequence(boundary):
    return [(float(p.x), float(p.y)) for p in boundary]


def same_sequence(a, b):
    if len(a) != len(b):
        return False
    return all(
        ((x1-x2)**2 + (y1-y2)**2)**0.5 <= TOL
        for (x1, y1), (x2, y2) in zip(a, b)
    )


def same_geometry(a, b):
    al, ar = xy_sequence(a.leftBound), xy_sequence(a.rightBound)
    bl, br = xy_sequence(b.leftBound), xy_sequence(b.rightBound)

    return (
        same_sequence(al, bl) and same_sequence(ar, br)
    ) or (
        same_sequence(al, br) and same_sequence(ar, bl)
    )


def relation_values(graph, method_name, lanelet):
    method = getattr(graph, method_name)
    result = method(lanelet)

    if result is None:
        return []

    if hasattr(result, "attributes"):
        return [result]

    try:
        return [
            item for item in result
            if hasattr(item, "attributes")
        ]
    except TypeError:
        return []


def lanelet_key(lanelet):
    return str(lanelet.attributes["source_lane_id"])


def describe(lanelet):
    return {
        "source_lane_id": lanelet_key(lanelet),
        "relation_id": str(lanelet.id),
        "left_way_id": str(lanelet.leftBound.id),
        "right_way_id": str(lanelet.rightBound.id),
        "left_point_count": len(lanelet.leftBound),
        "right_point_count": len(lanelet.rightBound),
    }


def main():
    for path in (MODEL_FILE, MANIFEST_FILE, OSM_FILE):
        if not path.is_file():
            raise FileNotFoundError(path)

    model = json.loads(MODEL_FILE.read_text())
    manifest = json.loads(MANIFEST_FILE.read_text())

    origin = lanelet_io.Origin(0.0, 0.0, 0.0)
    projector = projection.LocalCartesianProjector(origin)
    loaded_map = lanelet2.io.load(str(OSM_FILE), projector)

    rules = traffic_rules.create("de", "vehicle")
    graph = routing.RoutingGraph(loaded_map, rules)

    lanelets = {}
    for ll in loaded_map.laneletLayer:
        k = lanelet_key(ll)
        if k in lanelets:
            raise RuntimeError(f"Duplicate source_lane_id: {k}")
        lanelets[k] = ll

    expected = {
        (
            key(edge["source"]["source_lane_id"]),
            key(edge["target"]["source_lane_id"]),
        )
        for edge in manifest["lanelet_to_lanelet"]
    }

    actual = set()
    following_map = {}
    previous_map = {}

    for ll in loaded_map.laneletLayer:
        sk = lanelet_key(ll)
        following_map[sk] = set()

        for target in relation_values(graph, "following", ll):
            tk = lanelet_key(target)
            following_map[sk].add(tk)
            actual.add((sk, tk))

        previous_map[sk] = {
            lanelet_key(item)
            for item in relation_values(graph, "previous", ll)
        }

    extras = sorted(actual - expected)

    print("=" * 78)
    print("NEW_MAP_02 ROUTING DIAGNOSTIC")
    print("=" * 78)
    print("OSM:", OSM_FILE)
    print("Lanelets:", len(lanelets))
    print("Expected authoritative edges:", len(expected))
    print("Actual following edges:", len(actual))
    print("Extra edges:", len(extras))

    if not extras:
        print("No extra edges found.")
        return

    extra_keys = set()
    for source, target in extras:
        extra_keys.add(source)
        extra_keys.add(target)

    # Find geometry-duplicate partners for all extra-edge endpoints.
    duplicate_partners = {}
    model_ids = {
        key(record["source_lane_id"])
        for record in model["lanelets"]
    }

    for endpoint in sorted(extra_keys):
        if endpoint not in lanelets:
            continue

        ll = lanelets[endpoint]
        partners = []

        for other_key, other in lanelets.items():
            if other_key == endpoint:
                continue
            if same_geometry(ll, other):
                partners.append(other_key)

        duplicate_partners[endpoint] = partners

    inspect_keys = set(extra_keys)
    for partners in duplicate_partners.values():
        inspect_keys.update(partners)

    print("\n========== EXTRA EDGE DETAILS ==========")

    for index, (source, target) in enumerate(extras, 1):
        print(f"\nEXTRA EDGE {index}")
        print("SOURCE:", json.loads(source))
        print("TARGET:", json.loads(target))

        for label, endpoint in (("SOURCE", source), ("TARGET", target)):
            ll = lanelets[endpoint]
            print(f"\n  {label} OBJECT:")
            print("   ", json.dumps(describe(ll), ensure_ascii=False))

            partners = duplicate_partners.get(endpoint, [])
            print("    Geometry-duplicate partners:",
                  [json.loads(p) for p in partners])

            print("    following:")
            for item in sorted(following_map.get(endpoint, set())):
                print("      ", json.loads(item))

            print("    previous:")
            for item in sorted(previous_map.get(endpoint, set())):
                print("      ", json.loads(item))

            for method_name in ("left", "right"):
                neighbors = relation_values(graph, method_name, ll)
                print(f"    {method_name}:")
                if not neighbors:
                    print("       None")
                for neighbor in neighbors:
                    print("      ", json.dumps(
                        describe(neighbor), ensure_ascii=False
                    ))

        print("\n  AUTHORITY:")
        print("    Is authoritative:", (source, target) in expected)

    print("\n========== DUPLICATE PARTNER SUMMARY ==========")
    for endpoint in sorted(duplicate_partners):
        print(json.loads(endpoint), "=>",
              [json.loads(p) for p in duplicate_partners[endpoint]])

    print("\n========== ROUTINGGRAPH VALIDITY ==========")
    errors = graph.checkValidity(False) or []
    print("Validity error count:", len(errors))
    for error in errors:
        print(" ", error)


if __name__ == "__main__":
    main()
