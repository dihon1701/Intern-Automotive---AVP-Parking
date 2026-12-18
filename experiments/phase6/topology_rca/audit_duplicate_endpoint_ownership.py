import json
from pathlib import Path
from lanelet2.io import Origin, load
from lanelet2.projection import UtmProjector

base = Path(".")
topology = json.loads(
    (base / "metadrive_lanelet2_authoritative_topology_fine.json").read_text()
)
m = load(
    str(base / "metadrive_lanelet2_candidate_fine.osm"),
    UtmProjector(Origin(0, 0))
)

def key(ll):
    return tuple(json.loads(ll.attributes["source_lane_id"]))

lanelets = {key(ll): ll for ll in m.laneletLayer}

def sig_start(ll):
    return (ll.leftBound[0].id, ll.rightBound[0].id)

def sig_end(ll):
    return (ll.leftBound[-1].id, ll.rightBound[-1].id)

def fmt(k):
    return str(k)

auth_out = {}
auth_in = {}

for edge in topology["lanelet_to_lanelet"]:
    s = tuple(edge["source"]["source_lane_id"])
    t = tuple(edge["target"]["source_lane_id"])
    auth_out.setdefault(s, []).append(t)
    auth_in.setdefault(t, []).append(s)

extra_signatures = {
    (2972, 3949),
    (8408, 9385),
    (8318, 8549),
    (2882, 3859),
    (2972, 3203),
    (8318, 9295),
    (8408, 8639),
    (2882, 3113),
}

for signature in sorted(extra_signatures):
    print("\n" + "=" * 72)
    print("ENDPOINT SIGNATURE:", signature)

    end_owners = [
        k for k, ll in lanelets.items()
        if sig_end(ll) == signature
    ]
    start_owners = [
        k for k, ll in lanelets.items()
        if sig_start(ll) == signature
    ]

    print("\nLANELET END OWNERS:")
    for k in sorted(end_owners):
        print(" ", fmt(k))
        print("    authoritative successors:")
        for t in sorted(auth_out.get(k, [])):
            print("      ->", fmt(t))

    print("\nLANELET START OWNERS:")
    for k in sorted(start_owners):
        print(" ", fmt(k))
        print("    authoritative predecessors:")
        for s in sorted(auth_in.get(k, [])):
            print("      <-", fmt(s))

print("\n" + "=" * 72)
print("AUDIT COMPLETE")
