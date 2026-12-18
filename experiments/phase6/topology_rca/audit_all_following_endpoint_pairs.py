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

def source_key(ll):
    return tuple(json.loads(ll.attributes["source_lane_id"]))

def start_signature(ll):
    return (
        ll.leftBound[0].id,
        ll.rightBound[0].id
    )

def end_signature(ll):
    return (
        ll.leftBound[-1].id,
        ll.rightBound[-1].id
    )

lanelets = {
    source_key(ll): ll
    for ll in lane_map.laneletLayer
}

authoritative = {
    (
        tuple(edge["source"]["source_lane_id"]),
        tuple(edge["target"]["source_lane_id"])
    )
    for edge in topology["lanelet_to_lanelet"]
}

# Index all Lanelets by their start Point-ID signature.
starts = {}
for key, ll in lanelets.items():
    starts.setdefault(start_signature(ll), []).append(key)

# Enumerate all ordered endpoint-compatible pairs.
candidates = set()

for source_key_, source_ll in lanelets.items():
    signature = end_signature(source_ll)

    for target_key_ in starts.get(signature, []):
        if source_key_ == target_key_:
            continue
        candidates.add((source_key_, target_key_))

extras = candidates - authoritative
missing = authoritative - candidates

print("=" * 76)
print("LANELET ENDPOINT SIGNATURE AUDIT")
print("Loaded Lanelets:", len(lanelets))
print("Authoritative edges:", len(authoritative))
print("Endpoint-compatible ordered pairs:", len(candidates))
print("Authoritative pairs found:", len(candidates & authoritative))
print("Extra endpoint-compatible pairs:", len(extras))
print("Authoritative pairs missing:", len(missing))

print("\n" + "=" * 76)
print("EXTRA PAIRS")
for source, target in sorted(extras):
    print("SOURCE:", source)
    print("TARGET:", target)
    print("SOURCE END:", end_signature(lanelets[source]))
    print("TARGET START:", start_signature(lanelets[target]))
    print("-" * 50)

print("\n" + "=" * 76)
print("MISSING AUTHORITATIVE PAIRS")
for source, target in sorted(missing):
    print("SOURCE:", source)
    print("TARGET:", target)

print("\n" + "=" * 76)
print("SUMMARY")
print("Extra pairs:", len(extras))
print("Missing pairs:", len(missing))
