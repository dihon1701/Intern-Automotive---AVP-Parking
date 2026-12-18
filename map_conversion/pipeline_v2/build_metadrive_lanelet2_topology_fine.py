import os
from pathlib import Path
from collections import Counter, defaultdict

from config_loader import load_config
from io_utils import read_json, write_json_atomic
from validation import (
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

MODEL_FILE = OUTPUT_DIR / "metadrive_lanelet2_model_fine.json"
GRAPH_FILE = OUTPUT_DIR / "metadrive_topology_report_fine.json"
OUTPUT_FILE = OUTPUT_DIR / "metadrive_lanelet2_topology_candidates_fine.json"

if OUTPUT_FILE.exists():
    raise FileExistsError(
        f"Output already exists: {OUTPUT_FILE}. "
        "Refusing to overwrite."
    )


def validate_inputs(model, graph):
    require_dict(model, "Lanelet2 model")
    require_fields(
        model,
        ("lanelets", "areas"),
        "Lanelet2 model",
    )
    require_list(model["lanelets"], "model.lanelets")
    require_list(model["areas"], "model.areas")

    require_dict(graph, "topology report")
    require_fields(
        graph,
        ("summary", "graph_candidates"),
        "topology report",
    )
    require_dict(graph["summary"], "topology report.summary")
    require_list(
        graph["graph_candidates"],
        "topology report.graph_candidates",
    )

    if "geometry_only_candidates" in graph:
        require_list(
            graph["geometry_only_candidates"],
            "topology report.geometry_only_candidates",
        )


if not MODEL_FILE.is_file():
    raise FileNotFoundError(MODEL_FILE)

if not GRAPH_FILE.is_file():
    raise FileNotFoundError(GRAPH_FILE)

model = read_json(MODEL_FILE)
graph = read_json(GRAPH_FILE)

validate_inputs(model, graph)

# --------------------------------------------------
# 1. Build source ID lookup tables
# --------------------------------------------------

lanelet_lookup = {}

for lanelet in model["lanelets"]:
    source_id = tuple(lanelet["source_lane_id"])

    lanelet_lookup[source_id] = {
        "object_type": "LANELET",
        "source_lane_id": list(source_id),
        "source_role": lanelet["source_role"],
    }


area_lookup = {}

for area in model["areas"]:
    for source_id in area["source_lane_ids"]:
        source_id = tuple(source_id)

        area_lookup[source_id] = {
            "object_type": "AREA",
            "area_id": area["area_id"],
        }


def resolve(source_id):
    source_id = tuple(source_id)

    if source_id in lanelet_lookup:
        return lanelet_lookup[source_id]

    if source_id in area_lookup:
        return area_lookup[source_id]

    return {
        "object_type": "UNMAPPED",
        "source_lane_id": list(source_id),
    }


# --------------------------------------------------
# 2. Classify all original MetaDrive graph edges
# --------------------------------------------------

lanelet_to_lanelet = []
lanelet_to_area = []
area_to_lanelet = []
unmapped_edges = []

for index, edge in enumerate(graph["graph_candidates"], 1):

    source = resolve(edge["from_lane"])
    target = resolve(edge["to_lane"])

    record = {
        "edge_id": index,
        "source": source,
        "target": target,
        "shared_graph_node": edge["shared_graph_node"],
        "endpoint_distance_m": edge["endpoint_distance_m"],
        "heading_difference_deg": edge["heading_difference_deg"],
        "geometry_class": edge["geometry_class"],
        "source_status": "METADRIVE_GRAPH_CANDIDATE",
        "routing_validation": "PENDING_SEMANTIC_VALIDATION",
    }

    source_type = source["object_type"]
    target_type = target["object_type"]

    if source_type == "LANELET" and target_type == "LANELET":
        record["relationship"] = "LANELET_TO_LANELET"
        lanelet_to_lanelet.append(record)

    elif source_type == "LANELET" and target_type == "AREA":
        record["relationship"] = "LANELET_TO_AREA"
        lanelet_to_area.append(record)

    elif source_type == "AREA" and target_type == "LANELET":
        record["relationship"] = "AREA_TO_LANELET"
        area_to_lanelet.append(record)

    else:
        record["relationship"] = "UNMAPPED"
        unmapped_edges.append(record)


# --------------------------------------------------
# 3. Build candidate successor/predecessor index
# --------------------------------------------------

successor_candidates = defaultdict(list)
predecessor_candidates = defaultdict(list)

for edge in lanelet_to_lanelet:

    source_id = edge["source"]["source_lane_id"]
    target_id = edge["target"]["source_lane_id"]

    successor_candidates[str(source_id)].append(target_id)
    predecessor_candidates[str(target_id)].append(source_id)


# --------------------------------------------------
# 4. Build Area access index
# --------------------------------------------------

area_access = {}

for area in model["areas"]:

    area_id = area["area_id"]

    incoming = []
    outgoing = []

    for edge in lanelet_to_area:
        if edge["target"]["area_id"] == area_id:
            incoming.append(edge["source"]["source_lane_id"])

    for edge in area_to_lanelet:
        if edge["source"]["area_id"] == area_id:
            outgoing.append(edge["target"]["source_lane_id"])

    area_access[area_id] = {
        "incoming_lanelet_candidates": incoming,
        "outgoing_lanelet_candidates": outgoing,
        "incoming_count": len(incoming),
        "outgoing_count": len(outgoing),
        "routing_validation": "PENDING_SEMANTIC_VALIDATION",
    }


# --------------------------------------------------
# 5. Preserve geometry-only candidates separately
# --------------------------------------------------

geometry_only = []

for edge in graph.get("geometry_only_candidates", []):

    source = resolve(edge["from_lane"])
    target = resolve(edge["to_lane"])

    geometry_only.append({
        "source": source,
        "target": target,
        "endpoint_distance_m": edge["endpoint_distance_m"],
        "heading_difference_deg": edge["heading_difference_deg"],
        "geometry_class": edge["geometry_class"],
        "status": "GEOMETRY_ONLY_NOT_ACCEPTED",
    })


# --------------------------------------------------
# 6. Create output document
# --------------------------------------------------

relationship_counts = Counter()

for edge in (
    lanelet_to_lanelet
    + lanelet_to_area
    + area_to_lanelet
):
    relationship_counts[edge["relationship"]] += 1


output = {
    "metadata": {
        "source_model": str(MODEL_FILE),
        "source_topology_report": str(GRAPH_FILE),
        "source_lane_count": 48,
        "lanelet_count": len(model["lanelets"]),
        "area_count": len(model["areas"]),
        "original_graph_edge_count": len(graph["graph_candidates"]),
        "description": (
            "Candidate topology mapping from MetaDrive graph to "
            "Lanelet2 Lanelet and Area objects. "
            "All relations require semantic validation."
        ),
    },

    "summary": {
        "lanelet_to_lanelet_count": len(lanelet_to_lanelet),
        "lanelet_to_area_count": len(lanelet_to_area),
        "area_to_lanelet_count": len(area_to_lanelet),
        "unmapped_edge_count": len(unmapped_edges),
        "geometry_only_candidate_count": len(geometry_only),
        "relationship_counts": dict(relationship_counts),
    },

    "lanelet_to_lanelet": lanelet_to_lanelet,

    "lanelet_to_area": lanelet_to_area,

    "area_to_lanelet": area_to_lanelet,

    "area_access": area_access,

    "lanelet_routing_candidates": {
        "successors": dict(successor_candidates),
        "predecessors": dict(predecessor_candidates),
        "status": "CANDIDATES_NOT_FINAL_ROUTING",
    },

    "geometry_only_candidates": geometry_only,

    "unmapped_edges": unmapped_edges,

    "original_graph_edges": graph["graph_candidates"],

    "validation": {
        "source_mapping": "PASSED",
        "topology_validation": "NOT_FINALIZED",
        "routing_validation": "PENDING",
    },
}


# --------------------------------------------------
# 7. Validation before writing
# --------------------------------------------------

expected_lanelets = len(model["lanelets"])
expected_areas = len(model["areas"])

expected_area_source_ids = sum(
    len(area["source_lane_ids"])
    for area in model["areas"]
)

expected_graph_edges = len(graph["graph_candidates"])

assert len(lanelet_lookup) == expected_lanelets
assert len(area_lookup) == expected_area_source_ids

assert (
    len(lanelet_to_lanelet)
    + len(lanelet_to_area)
    + len(area_to_lanelet)
    + len(unmapped_edges)
    == expected_graph_edges
)

assert len(unmapped_edges) == 0
assert len(area_access) == expected_areas

for area_id, access in area_access.items():
    assert access["incoming_count"] == 2, (
        f"{area_id}: expected 2 incoming, "
        f"got {access['incoming_count']}"
    )
    assert access["outgoing_count"] == 2, (
        f"{area_id}: expected 2 outgoing, "
        f"got {access['outgoing_count']}"
    )

assert len(lanelet_to_area) == sum(
    access["incoming_count"]
    for access in area_access.values()
)

assert len(area_to_lanelet) == sum(
    access["outgoing_count"]
    for access in area_access.values()
)


write_json_atomic(OUTPUT_FILE, output)


# --------------------------------------------------
# 8. Print report
# --------------------------------------------------

print("\n========== TOPOLOGY MAPPING SUMMARY ==========")

print("Lanelet objects:", len(lanelet_lookup))
print("Area objects:", len(model["areas"]))
print("Mapped source IDs:", len(lanelet_lookup) + len(area_lookup))

print("\n========== RELATIONSHIP COUNTS ==========")

print("Lanelet -> Lanelet:", len(lanelet_to_lanelet))
print("Lanelet -> Area:", len(lanelet_to_area))
print("Area -> Lanelet:", len(area_to_lanelet))
print("Unmapped:", len(unmapped_edges))

print("\n========== AREA ACCESS SUMMARY ==========")

for area_id, access in area_access.items():
    print(
        f"{area_id}: "
        f"{access['incoming_count']} incoming, "
        f"{access['outgoing_count']} outgoing"
    )

print("\n========== GEOMETRY-ONLY CANDIDATES ==========")
print("Preserved separately:", len(geometry_only))
print("Accepted into graph:", 0)

print("\n========== VALIDATION ==========")
print("Source mapping: PASSED")
print("Edge partition: PASSED")
print("Area access mapping: PASSED")
print("Final routing validation: PENDING")

print("\nOutput:", OUTPUT_FILE)
print("File size:", OUTPUT_FILE.stat().st_size, "bytes")
