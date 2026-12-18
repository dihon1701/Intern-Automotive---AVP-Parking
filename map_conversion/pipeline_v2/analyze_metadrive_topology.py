import math
import os

from metadrive import MetaDriveEnv

from config_loader import load_config
from io_utils import read_json, write_json_atomic
from validation import (
    require,
    require_dict,
    require_fields,
    require_list,
)


# ============================================================
# CONFIGURATION
# ============================================================

CONFIG_FILE = os.environ.get("AVP_CONFIG_FILE")
OUTPUT_DIR = os.environ.get("AVP_OUTPUT_DIR")

if not CONFIG_FILE:
    raise RuntimeError("AVP_CONFIG_FILE is not set")

if not OUTPUT_DIR:
    raise RuntimeError("AVP_OUTPUT_DIR is not set")

PIPELINE_CONFIG = load_config(CONFIG_FILE)

OUTPUT_DIR = os.path.abspath(os.path.expanduser(OUTPUT_DIR))

INPUT_FILE = os.path.join(
    OUTPUT_DIR,
    "metadrive_geometry_fine.json",
)

OUTPUT_FILE = os.path.join(
    OUTPUT_DIR,
    "metadrive_topology_report_fine.json",
)

ENDPOINT_TOLERANCE = 0.10        # meters
SAME_DIRECTION_TOLERANCE = 10.0  # degrees
OPPOSITE_DIRECTION_MIN = 170.0   # degrees

MAP_CONFIG = PIPELINE_CONFIG["map"]


# ============================================================
# GEOMETRY HELPERS
# ============================================================

def distance_2d(a, b):
    return math.hypot(
        float(a[0]) - float(b[0]),
        float(a[1]) - float(b[1])
    )


def angle_difference_deg(angle_a, angle_b):
    """
    Smallest absolute angular difference in degrees.
    Result is in [0, 180].
    """
    delta = (angle_b - angle_a + math.pi) % (2.0 * math.pi) - math.pi
    return abs(math.degrees(delta))


def classify_heading(angle_diff):
    if angle_diff <= SAME_DIRECTION_TOLERANCE:
        return "CONTINUOUS_DIRECTION"

    if angle_diff >= OPPOSITE_DIRECTION_MIN:
        return "OPPOSITE_DIRECTION"

    return "OTHER_DIRECTION"


def lane_id_to_string(lane_id):
    return f"({lane_id[0]}, {lane_id[1]}, {lane_id[2]})"


# ============================================================
# LOAD EXPORTED GEOMETRY
# ============================================================

def load_geometry():
    if not os.path.exists(INPUT_FILE):
        raise FileNotFoundError(INPUT_FILE)

    dataset = read_json(INPUT_FILE)

    require_fields(
        dataset,
        ("metadata", "lanes"),
        "geometry dataset",
    )

    metadata = require_dict(
        dataset["metadata"],
        "geometry metadata",
    )

    lanes = require_list(
        dataset["lanes"],
        "geometry lanes",
    )

    require_fields(
        metadata,
        ("lane_count", "map_config"),
        "geometry metadata",
    )

    require(
        type(metadata["lane_count"]) is int,
        "metadata.lane_count must be an integer",
    )

    require(
        metadata["lane_count"] == len(lanes),
        "metadata.lane_count does not match actual lane count",
    )

    require(
        metadata["map_config"] == MAP_CONFIG,
        "Geometry map_config does not match pipeline config",
    )

    lane_ids = [tuple(item["lane_id"]) for item in lanes]

    require(
        len(set(lane_ids)) == len(lane_ids),
        "Duplicate lane IDs in geometry JSON",
    )

    return dataset, lanes


# ============================================================
# EXTRACT LIVE METADRIVE GRAPH
# ============================================================

def extract_live_graph(network):
    graph_lanes = []

    for start_node, destinations in network.graph.items():
        for end_node, lane_list in destinations.items():
            for lane_index, lane in enumerate(lane_list):
                graph_lanes.append({
                    "lane_id": (
                        str(start_node),
                        str(end_node),
                        int(lane_index)
                    ),
                    "lane_object": lane
                })

    return graph_lanes


# ============================================================
# GRAPH CANDIDATES
# ============================================================

def analyze_graph_candidates(geometry_lanes, graph_lanes):
    graph_ids = {
        item["lane_id"]
        for item in graph_lanes
    }

    geometry_ids = {
        tuple(item["lane_id"])
        for item in geometry_lanes
    }

    if graph_ids != geometry_ids:
        missing_in_json = sorted(graph_ids - geometry_ids)
        missing_in_graph = sorted(geometry_ids - graph_ids)

        raise ValueError(
            "Lane ID mismatch between JSON and live MetaDrive graph.\n"
            f"Missing in JSON: {missing_in_json}\n"
            f"Missing in graph: {missing_in_graph}"
        )

    graph_candidates = []

    for source in geometry_lanes:
        source_id = tuple(source["lane_id"])

        for target in geometry_lanes:
            target_id = tuple(target["lane_id"])

            if source_id == target_id:
                continue

            # Graph topology condition:
            # source end node == target start node
            if source_id[1] != target_id[0]:
                continue

            endpoint_distance = distance_2d(
                source["end"],
                target["start"]
            )

            heading_diff = angle_difference_deg(
                source["heading_end_rad"],
                target["heading_start_rad"]
            )

            graph_candidates.append({
                "from_lane": list(source_id),
                "to_lane": list(target_id),
                "shared_graph_node": source_id[1],
                "endpoint_distance_m": endpoint_distance,
                "heading_difference_deg": heading_diff,
                "geometry_class": classify_heading(heading_diff),
                "endpoint_within_tolerance":
                    endpoint_distance <= ENDPOINT_TOLERANCE
            })

    return graph_candidates


# ============================================================
# GEOMETRY-ONLY CANDIDATES
# ============================================================

def analyze_geometry_only_candidates(
    geometry_lanes,
    graph_candidates
):
    graph_pairs = {
        (
            tuple(item["from_lane"]),
            tuple(item["to_lane"])
        )
        for item in graph_candidates
    }

    geometry_candidates = []

    for source in geometry_lanes:
        source_id = tuple(source["lane_id"])

        for target in geometry_lanes:
            target_id = tuple(target["lane_id"])

            if source_id == target_id:
                continue

            if (source_id, target_id) in graph_pairs:
                continue

            endpoint_distance = distance_2d(
                source["end"],
                target["start"]
            )

            if endpoint_distance > ENDPOINT_TOLERANCE:
                continue

            heading_diff = angle_difference_deg(
                source["heading_end_rad"],
                target["heading_start_rad"]
            )

            geometry_candidates.append({
                "from_lane": list(source_id),
                "to_lane": list(target_id),
                "endpoint_distance_m": endpoint_distance,
                "heading_difference_deg": heading_diff,
                "geometry_class": classify_heading(heading_diff),
                "status": "GEOMETRY_ONLY_CANDIDATE"
            })

    return geometry_candidates


# ============================================================
# BUILD PER-LANE CANDIDATE INDEX
# ============================================================

def build_lane_candidate_index(
    geometry_lanes,
    graph_candidates,
    geometry_candidates
):
    result = []

    for lane in geometry_lanes:
        lane_id = tuple(lane["lane_id"])

        graph_successors = [
            item for item in graph_candidates
            if tuple(item["from_lane"]) == lane_id
        ]

        graph_predecessors = [
            item for item in graph_candidates
            if tuple(item["to_lane"]) == lane_id
        ]

        geometry_successors = [
            item for item in geometry_candidates
            if tuple(item["from_lane"]) == lane_id
        ]

        geometry_predecessors = [
            item for item in geometry_candidates
            if tuple(item["to_lane"]) == lane_id
        ]

        result.append({
            "lane_id": list(lane_id),
            "graph_successor_candidates": graph_successors,
            "graph_predecessor_candidates": graph_predecessors,
            "geometry_only_successor_candidates": geometry_successors,
            "geometry_only_predecessor_candidates":
                geometry_predecessors
        })

    return result


# ============================================================
# MAIN
# ============================================================

def main():
    if os.path.exists(OUTPUT_FILE):
        raise FileExistsError(
            f"Report already exists: {OUTPUT_FILE}\n"
            "Rename or back up the old report before running again."
        )

    print("========== LOAD GEOMETRY JSON ==========")

    dataset, geometry_lanes = load_geometry()

    print("JSON lane count:", len(geometry_lanes))

    env = MetaDriveEnv({
        "use_render": False,
        "traffic_density": 0,
        "log_level": 50,
        "map_config": MAP_CONFIG,
    })

    try:
        print("\n========== INITIALIZE METADRIVE ==========")

        env.reset()

        network = env.current_map.road_network

        print("Map type:", type(env.current_map).__name__)

        graph_lanes = extract_live_graph(network)

        print("Live graph lane count:", len(graph_lanes))

        print("\n========== VERIFY LANE IDS ==========")

        graph_candidates = analyze_graph_candidates(
            geometry_lanes,
            graph_lanes
        )

        print("Lane ID comparison: PASSED")
        print("Graph candidate count:", len(graph_candidates))

        print("\n========== ANALYZE GEOMETRY-ONLY PAIRS ==========")

        geometry_candidates = analyze_geometry_only_candidates(
            geometry_lanes,
            graph_candidates
        )

        print(
            "Geometry-only candidate count:",
            len(geometry_candidates)
        )

        same_direction = [
            item for item in geometry_candidates
            if item["geometry_class"] == "CONTINUOUS_DIRECTION"
        ]

        opposite_direction = [
            item for item in geometry_candidates
            if item["geometry_class"] == "OPPOSITE_DIRECTION"
        ]

        other_direction = [
            item for item in geometry_candidates
            if item["geometry_class"] == "OTHER_DIRECTION"
        ]

        print("  Same direction:", len(same_direction))
        print("  Opposite direction:", len(opposite_direction))
        print("  Other direction:", len(other_direction))

        print("\n========== GRAPH CANDIDATE DETAILS ==========")

        for item in graph_candidates:
            print(
                f"{lane_id_to_string(item['from_lane'])} -> "
                f"{lane_id_to_string(item['to_lane'])} | "
                f"node={item['shared_graph_node']} | "
                f"distance={item['endpoint_distance_m']:.4f} m | "
                f"heading={item['heading_difference_deg']:.2f} deg | "
                f"{item['geometry_class']}"
            )

        print("\n========== GEOMETRY-ONLY: SAME DIRECTION ==========")

        for item in same_direction:
            print(
                f"{lane_id_to_string(item['from_lane'])} -> "
                f"{lane_id_to_string(item['to_lane'])} | "
                f"distance={item['endpoint_distance_m']:.4f} m | "
                f"heading={item['heading_difference_deg']:.2f} deg"
            )

        lane_index = build_lane_candidate_index(
            geometry_lanes,
            graph_candidates,
            geometry_candidates
        )

        report = {
            "metadata": {
                "source_geometry_file": INPUT_FILE,
                "map_type": type(env.current_map).__name__,
                "lane_count": len(geometry_lanes),
                "endpoint_tolerance_m": ENDPOINT_TOLERANCE,
                "same_direction_tolerance_deg":
                    SAME_DIRECTION_TOLERANCE,
                "opposite_direction_min_deg":
                    OPPOSITE_DIRECTION_MIN,
                "note": (
                    "All connections are candidates only. "
                    "They are not automatically accepted as "
                    "Lanelet2 routing successors."
                )
            },
            "summary": {
                "geometry_lane_count": len(geometry_lanes),
                "live_graph_lane_count": len(graph_lanes),
                "lane_id_match": True,
                "graph_candidate_count": len(graph_candidates),
                "geometry_only_candidate_count":
                    len(geometry_candidates),
                "geometry_only_same_direction_count":
                    len(same_direction),
                "geometry_only_opposite_direction_count":
                    len(opposite_direction),
                "geometry_only_other_direction_count":
                    len(other_direction)
            },
            "graph_candidates": graph_candidates,
            "geometry_only_candidates": geometry_candidates,
            "per_lane_candidates": lane_index
        }

        write_json_atomic(OUTPUT_FILE, report)

        print("\n========== REPORT SAVED ==========")
        print(OUTPUT_FILE)

    finally:
        env.close()
        print("\nMetaDrive environment closed.")


if __name__ == "__main__":
    main()
