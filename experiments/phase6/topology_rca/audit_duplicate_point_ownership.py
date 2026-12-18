import json
import xml.etree.ElementTree as ET
from collections import defaultdict

root = ET.parse("metadrive_lanelet2_candidate_fine.osm").getroot()

nodes = {}
for n in root.findall("node"):
    nodes[n.attrib["id"]] = (n.attrib.get("lat"), n.attrib.get("lon"))

ways = {}
node_to_ways = defaultdict(list)

for w in root.findall("way"):
    wid = w.attrib["id"]
    refs = [nd.attrib["ref"] for nd in w.findall("nd")]
    ways[wid] = refs
    for ref in refs:
        node_to_ways[ref].append(wid)

relations = {}
way_to_relations = defaultdict(list)

for r in root.findall("relation"):
    rid = r.attrib["id"]
    tags = {t.attrib["k"]: t.attrib["v"] for t in r.findall("tag")}
    members = [
        (m.attrib["type"], m.attrib["ref"], m.attrib.get("role", ""))
        for m in r.findall("member")
    ]
    relations[rid] = (tags, members)

    for typ, ref, role in members:
        if typ == "way":
            way_to_relations[ref].append((rid, role, tags))

signatures = {
    (2972, 3949),
    (8408, 9385),
    (8318, 8549),
    (2882, 3859),
    (2972, 3203),
    (8318, 9295),
    (8408, 8639),
    (2882, 3113),
}

def relation_description(rid, role, tags):
    sid = tags.get("source_lane_id")
    if sid:
        try:
            sid = tuple(json.loads(sid))
        except Exception:
            pass
    return {
        "relation_id": rid,
        "type": tags.get("type"),
        "subtype": tags.get("subtype"),
        "source_lane_id": sid,
        "source_area_id": tags.get("source_area_id"),
        "member_role": role,
    }

for signature in sorted(signatures):
    print("\n" + "=" * 76)
    print("POINT SIGNATURE:", signature)

    for pid_int in signature:
        pid = str(pid_int)
        print(f"\nPOINT {pid} coordinates:", nodes.get(pid))

        point_ways = node_to_ways.get(pid, [])
        print("Referenced by Ways:", len(point_ways))

        for wid in point_ways:
            refs = ways[wid]
            positions = [i for i, ref in enumerate(refs) if ref == pid]
            print(
                f"  WAY {wid}: node_count={len(refs)}, "
                f"positions={positions}"
            )

            owners = way_to_relations.get(wid, [])
            if not owners:
                print("    Relations: NONE")
            else:
                for rid, role, tags in owners:
                    print("    ", relation_description(rid, role, tags))

print("\n" + "=" * 76)
print("AUDIT COMPLETE")
