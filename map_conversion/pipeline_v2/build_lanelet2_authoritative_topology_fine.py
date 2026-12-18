import os
from pathlib import Path
from collections import Counter

from config_loader import load_config
from io_utils import read_json, write_json_atomic
from validation import (
    require,
    require_dict,
    require_fields,
    require_list,
)


CONFIG_FILE = os.environ.get("AVP_CONFIG_FILE")
OUTPUT_DIR = os.environ.get("AVP_OUTPUT_DIR")

if not CONFIG_FILE:
    raise RuntimeError("AVP_CONFIG_FILE is required")

if not OUTPUT_DIR:
    raise RuntimeError("AVP_OUTPUT_DIR is required")

PIPELINE_CONFIG = load_config(CONFIG_FILE)

OUTPUT_DIR = Path(
    os.path.abspath(os.path.expanduser(OUTPUT_DIR))
)

TOPOLOGY_FILE = (
    OUTPUT_DIR / "metadrive_lanelet2_topology_candidates_fine.json"
)
OUTPUT_FILE = (
    OUTPUT_DIR / "metadrive_lanelet2_authoritative_topology_fine.json"
)

if OUTPUT_FILE.exists():
    raise FileExistsError(
        f"Output already exists: {OUTPUT_FILE}. "
        "Refusing to overwrite."
    )


def validate_topology(topology):
    require_dict(topology, "topology")
    require_fields(
        topology,
        (
            "lanelet_to_lanelet",
            "lanelet_to_area",
            "area_to_lanelet",
            "area_access",
        ),
        "topology",
    )

    require_list(
        topology["lanelet_to_lanelet"],
        "topology.lanelet_to_lanelet",
    )
    require_list(
        topology["lanelet_to_area"],
        "topology.lanelet_to_area",
    )
    require_list(
        topology["area_to_lanelet"],
        "topology.area_to_lanelet",
    )
    require_dict(
        topology["area_access"],
        "topology.area_access",
    )


if not TOPOLOGY_FILE.is_file():
    raise FileNotFoundError(TOPOLOGY_FILE)

topology = read_json(TOPOLOGY_FILE)
validate_topology(topology)

# Preserve only the accepted source graph relationships.
lanelet_edges = topology["lanelet_to_lanelet"]
lanelet_to_area = topology["lanelet_to_area"]
area_to_lanelet = topology["area_to_lanelet"]

metadata = topology["metadata"]
require_dict(metadata, "topology.metadata")
require_fields(
    metadata,
    ("lanelet_count", "area_count"),
    "topology.metadata",
)

lanelet_count = metadata["lanelet_count"]
area_count = metadata["area_count"]

require(
    isinstance(lanelet_count, int) and not isinstance(lanelet_count, bool)
    and lanelet_count >= 0,
    "topology.metadata.lanelet_count must be a non-negative integer",
)
require(
    isinstance(area_count, int) and not isinstance(area_count, bool)
    and area_count >= 0,
    "topology.metadata.area_count must be a non-negative integer",
)

# Validate that the source topology relationships form a complete partition.
area_access = topology["area_access"]

incoming_total = 0
outgoing_total = 0

for area_id, access in area_access.items():
    require_dict(access, f"topology.area_access.{area_id}")
    require_fields(
        access,
        ("incoming_lanelet_candidates", "outgoing_lanelet_candidates"),
        f"topology.area_access.{area_id}",
    )

    incoming = access["incoming_lanelet_candidates"]
    outgoing = access["outgoing_lanelet_candidates"]

    require_list(incoming, f"{area_id}.incoming_lanelet_candidates")
    require_list(outgoing, f"{area_id}.outgoing_lanelet_candidates")

    assert len(incoming) == 2, (area_id, "incoming", len(incoming))
    assert len(outgoing) == 2, (area_id, "outgoing", len(outgoing))

    incoming_total += len(incoming)
    outgoing_total += len(outgoing)

assert len(area_access) == area_count
assert len(lanelet_to_area) == incoming_total
assert len(area_to_lanelet) == outgoing_total

manifest = {
    "metadata": {
        "source": "MetaDrive",
        "description": (
            "Authoritative topology whitelist for Lanelet2 planning. "
            "Geometry-inferred connections are not accepted automatically."
        ),
        "geometry_file": "metadrive_lanelet2_candidate_fine.osm",
        "topology_source": "metadrive_lanelet2_topology_candidates_fine.json",
    },
    "summary": {
        "lanelet_count": lanelet_count,
        "area_count": area_count,
        "accepted_lanelet_to_lanelet_edges": len(lanelet_edges),
        "accepted_lanelet_to_area_edges": len(lanelet_to_area),
        "accepted_area_to_lanelet_edges": len(area_to_lanelet),
    },
    "lanelet_to_lanelet": lanelet_edges,
    "lanelet_to_area": lanelet_to_area,
    "area_to_lanelet": area_to_lanelet,
}

write_json_atomic(OUTPUT_FILE, manifest)

print("========== AUTHORITATIVE TOPOLOGY ==========")
print("Lanelet -> Lanelet:", len(lanelet_edges))
print("Lanelet -> Area:", len(lanelet_to_area))
print("Area -> Lanelet:", len(area_to_lanelet))
print("Areas:", len(area_access))
print("All Area access checks: PASS")
print("[PASS] Manifest written:", OUTPUT_FILE)
print("File size:", OUTPUT_FILE.stat().st_size, "bytes")
