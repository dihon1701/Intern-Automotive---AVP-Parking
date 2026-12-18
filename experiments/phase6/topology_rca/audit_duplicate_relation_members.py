import json
import xml.etree.ElementTree as ET
from pathlib import Path

base = Path(".")
topology = json.loads(
    (base / "metadrive_lanelet2_authoritative_topology_fine.json").read_text()
)

root = ET.parse("metadrive_lanelet2_candidate_fine.osm").getroot()

relation_by_source = {}

for rel in root.findall("relation"):
    tags = {
        t.attrib["k"]: t.attrib["v"]
        for t in rel.findall("tag")
    }

    if tags.get("type") != "lanelet":
        continue

    sid = tags.get("source_lane_id")
    if not sid:
        continue

    key = tuple(json.loads(sid))
    members = [
        (m.attrib["role"], m.attrib["ref"])
        for m in rel.findall("member")
        if m.attrib["type"] == "way"
    ]

    relation_by_source[key] = {
        "relation_id": rel.attrib["id"],
        "members": members,
    }

duplicate_pairs = [
    (
        ("-1P0_0_", "1P2_0_", 0),
        ("-1P0_0_", "1P3_3_", 0),
    ),
    (
        ("-2P0_0_", "2P2_0_", 0),
        ("-2P0_0_", "2P3_3_", 0),
    ),
    (
        ("1P0_1_", "2P1_3_", 0),
        ("1P0_1_", "2P4_0_", 0),
    ),
    (
        ("1P1_7_", "->>>", 0),
        ("1P4_9_", "->>>", 0),
    ),
    (
        ("1P2_9_", "1P0_0_", 0),
        ("1P3_7_", "1P0_0_", 0),
    ),
    (
        ("2P1_7_", "-1P0_1_", 0),
        ("2P4_9_", "-1P0_1_", 0),
    ),
    (
        ("2P2_9_", "2P0_0_", 0),
        ("2P3_7_", "2P0_0_", 0),
    ),
    (
        (">>>", "1P1_3_", 0),
        (">>>", "1P4_0_", 0),
    ),
]

auth_out = {}
auth_in = {}

for edge in topology["lanelet_to_lanelet"]:
    s = tuple(edge["source"]["source_lane_id"])
    t = tuple(edge["target"]["source_lane_id"])
    auth_out.setdefault(s, []).append(t)
    auth_in.setdefault(t, []).append(s)

def show_lane(key):
    info = relation_by_source.get(key)

    print("\n  LANE:", key)

    if info is None:
        print("    ERROR: Relation not found")
        return

    print("    Relation ID:", info["relation_id"])
    print("    Members:", info["members"])

    print("    Authoritative predecessors:")
    for pred in sorted(auth_in.get(key, [])):
        print("      ", pred)

    print("    Authoritative successors:")
    for succ in sorted(auth_out.get(key, [])):
        print("      ", succ)

for index, pair in enumerate(duplicate_pairs, 1):
    print("\n" + "=" * 76)
    print("DUPLICATE GROUP", index)

    show_lane(pair[0])
    show_lane(pair[1])

print("\n" + "=" * 76)
print("SUMMARY")
print("Duplicate groups:", len(duplicate_pairs))
print("Duplicate Lanelets:", len(duplicate_pairs) * 2)
print("Relations found:", sum(k in relation_by_source for p in duplicate_pairs for k in p))
