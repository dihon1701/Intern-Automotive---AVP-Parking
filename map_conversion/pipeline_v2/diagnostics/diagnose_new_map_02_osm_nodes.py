#!/usr/bin/env python3

import json
import xml.etree.ElementTree as ET
from pathlib import Path

RUN = Path.home() / "metadrive_lanelet2_phase6_remediation/NEW_MAP_02"
OSM = RUN / "metadrive_lanelet2_candidate_fine.osm"
MANIFEST = RUN / "metadrive_lanelet2_authoritative_topology_fine.json"

root = ET.parse(OSM).getroot()

nodes = {
    n.attrib["id"]: (float(n.attrib["lat"]), float(n.attrib["lon"]))
    for n in root.findall("node")
}

ways = {}
for way in root.findall("way"):
    ways[way.attrib["id"]] = [
        nd.attrib["ref"] for nd in way.findall("nd")
    ]

relations = {}
for rel in root.findall("relation"):
    tags = {t.attrib["k"]: t.attrib["v"] for t in rel.findall("tag")}
    if tags.get("type") != "lanelet":
        continue

    members = {
        m.attrib["role"]: m.attrib["ref"]
        for m in rel.findall("member")
        if m.attrib["type"] == "way"
    }

    if "left" in members and "right" in members:
        try:
            source_id = json.loads(tags["source_lane_id"])
        except (KeyError, json.JSONDecodeError):
            continue

        relations[json.dumps(source_id, separators=(",", ":"))] = {
            "relation_id": rel.attrib["id"],
            "left": members["left"],
            "right": members["right"],
        }

manifest = json.loads(MANIFEST.read_text())

expected = {
    (
        json.dumps(e["source"]["source_lane_id"], separators=(",", ":")),
        json.dumps(e["target"]["source_lane_id"], separators=(",", ":")),
    )
    for e in manifest["lanelet_to_lanelet"]
}

# Reproduce actual following edges through Lanelet2.
import lanelet2
import lanelet2.io as lanelet_io
import lanelet2.projection as projection
import lanelet2.routing as routing
import lanelet2.traffic_rules as traffic_rules

projector = projection.LocalCartesianProjector(
    lanelet_io.Origin(0.0, 0.0, 0.0)
)
loaded = lanelet2.io.load(str(OSM), projector)
graph = routing.RoutingGraph(
    loaded, traffic_rules.create("de", "vehicle")
)

actual = set()
for ll in loaded.laneletLayer:
    s = str(ll.attributes["source_lane_id"])
    for target in graph.following(ll):
        t = str(target.attributes["source_lane_id"])
        actual.add((s, t))

extras = sorted(actual - expected)


def endpoint_info(source_id, side, end):
    rel = relations[source_id]
    way_id = rel[side]
    refs = ways[way_id]
    node_id = refs[-1] if end == "end" else refs[0]
    return {
        "way": way_id,
        "node": node_id,
        "coordinate": nodes[node_id],
    }


def show(source_id, label):
    rel = relations[source_id]
    print(f"  {label}: {json.loads(source_id)}")
    print(f"    Relation: {rel['relation_id']}")

    for side in ("left", "right"):
        print(
            f"    {side}:",
            "start =", endpoint_info(source_id, side, "start"),
            "| end =", endpoint_info(source_id, side, "end"),
        )


print("=" * 78)
print("NEW_MAP_02 OSM NODE IDENTITY AUDIT")
print("Extra edges:", len(extras))
print("=" * 78)

for i, (source, target) in enumerate(extras, 1):
    print(f"\nEXTRA EDGE {i}")
    show(source, "SOURCE")
    show(target, "TARGET")

    s_left = endpoint_info(source, "left", "end")
    s_right = endpoint_info(source, "right", "end")
    t_left = endpoint_info(target, "left", "start")
    t_right = endpoint_info(target, "right", "start")

    exact = (
        s_left["node"] == t_left["node"]
        and s_right["node"] == t_right["node"]
    )
    swapped = (
        s_left["node"] == t_right["node"]
        and s_right["node"] == t_left["node"]
    )

    print("  ENDPOINT NODE MATCH:")
    print("    same left/right:", exact)
    print("    swapped:", swapped)
    print(
        "    source-end node IDs:",
        s_left["node"], s_right["node"]
    )
    print(
        "    target-start node IDs:",
        t_left["node"], t_right["node"]
    )

print("\n========== SUMMARY ==========")
print("Relations:", len(relations))
print("Ways:", len(ways))
print("Nodes:", len(nodes))
print("Extra edges:", len(extras))
