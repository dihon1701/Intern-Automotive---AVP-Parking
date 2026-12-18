import os
from pathlib import Path

from config_loader import load_config
from io_utils import read_json
from validation import require_dict, require_fields, require_list

CONFIG_FILE = os.environ.get("AVP_CONFIG_FILE")
OUTPUT_DIR = os.environ.get("AVP_OUTPUT_DIR")

if not CONFIG_FILE or not OUTPUT_DIR:
    raise RuntimeError(
        "AVP_CONFIG_FILE and AVP_OUTPUT_DIR are required"
    )

PIPELINE_CONFIG = load_config(CONFIG_FILE)
OUTPUT_DIR = Path(os.path.abspath(os.path.expanduser(OUTPUT_DIR)))

SOURCE_FILE = OUTPUT_DIR / "metadrive_lanelet2_topology_candidates_fine.json"
MANIFEST_FILE = OUTPUT_DIR / "metadrive_lanelet2_authoritative_topology_fine.json"

if not SOURCE_FILE.is_file():
    raise FileNotFoundError(f"Source topology not found: {SOURCE_FILE}")

if not MANIFEST_FILE.is_file():
    raise FileNotFoundError(f"Authoritative manifest not found: {MANIFEST_FILE}")

source = read_json(SOURCE_FILE)
manifest = read_json(MANIFEST_FILE)

require_dict(source, "source topology")
require_fields(
    source,
    ["lanelet_to_lanelet", "lanelet_to_area", "area_to_lanelet", "area_access"],
    "source topology",
)

require_dict(manifest, "authoritative manifest")
require_fields(
    manifest,
    ["metadata", "summary", "lanelet_to_lanelet", "lanelet_to_area", "area_to_lanelet"],
    "authoritative manifest",
)

for key in ("lanelet_to_lanelet", "lanelet_to_area", "area_to_lanelet"):
    require_list(source[key], f"source.{key}")
    require_list(manifest[key], f"manifest.{key}")

require_dict(source["area_access"], "source.area_access")
require_dict(manifest["metadata"], "manifest.metadata")
require_dict(manifest["summary"], "manifest.summary")

checks = {}

# Exact equality, including order and all edge metadata.
for key in (
    "lanelet_to_lanelet",
    "lanelet_to_area",
    "area_to_lanelet",
):
    checks[f"{key}_exact_match"] = (
        manifest[key] == source[key]
    )

# Verify source metadata and manifest counts.
require_dict(source.get("metadata"), "source.metadata")

source_metadata = source["metadata"]
manifest_summary = manifest["summary"]

for field in ("lanelet_count", "area_count"):
    if field not in source_metadata:
        raise ValueError(f"Missing source.metadata.{field}")
    if field not in manifest_summary:
        raise ValueError(f"Missing manifest.summary.{field}")

checks["lanelet_count_matches_source"] = (
    manifest_summary["lanelet_count"]
    == source_metadata["lanelet_count"]
)
checks["area_count_matches_source"] = (
    manifest_summary["area_count"]
    == source_metadata["area_count"]
)

# Verify source Area access metadata.
area_access = source["area_access"]

checks["area_count_matches_access"] = (
    len(area_access) == source_metadata["area_count"]
)

for area_id, access in area_access.items():
    incoming = access["incoming_lanelet_candidates"]
    outgoing = access["outgoing_lanelet_candidates"]

    checks[f"{area_id}_incoming_2"] = (
        len(incoming) == 2 and access["incoming_count"] == 2
    )
    checks[f"{area_id}_outgoing_2"] = (
        len(outgoing) == 2 and access["outgoing_count"] == 2
    )

# Verify relationship counts against the source topology.
checks["lanelet_edges_match_source"] = (
    len(manifest["lanelet_to_lanelet"])
    == len(source["lanelet_to_lanelet"])
)
checks["lanelet_to_area_match_source"] = (
    len(manifest["lanelet_to_area"])
    == len(source["lanelet_to_area"])
)
checks["area_to_lanelet_match_source"] = (
    len(manifest["area_to_lanelet"])
    == len(source["area_to_lanelet"])
)

print("========== AUTHORITATIVE TOPOLOGY VALIDATION ==========")

for name, passed in checks.items():
    print(f"[{'PASS' if passed else 'FAIL'}] {name}")

failed = [name for name, passed in checks.items() if not passed]

print("\nTotal checks:", len(checks))
print("Passed:", len(checks) - len(failed))
print("Failed:", len(failed))

if failed:
    print("\nFINAL STATUS: FAILED")
    raise SystemExit(1)

print("\nFINAL STATUS: AUTHORITATIVE_TOPOLOGY_VALIDATED")
