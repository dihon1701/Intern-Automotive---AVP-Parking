
import os
from pathlib import Path
from math import hypot

from config_loader import load_config
from io_utils import read_json, write_json_atomic
from validation import (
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
    raise RuntimeError("AVP_CONFIG_FILE is required")

if not OUTPUT_DIR:
    raise RuntimeError("AVP_OUTPUT_DIR is required")

PIPELINE_CONFIG = load_config(CONFIG_FILE)

OUTPUT_DIR = Path(
    os.path.abspath(os.path.expanduser(OUTPUT_DIR))
)

INPUT_FILE = OUTPUT_DIR / "metadrive_lane_classification_fine.json"

OUTPUT_FILE = OUTPUT_DIR / "metadrive_lanelet2_model_fine.json"

TOLERANCE = 0.02  # meters


# Each physical parking space is represented by two
# opposite-direction MetaDrive lane objects.
# Pair candidates are discovered dynamically from lane IDs,
# then verified using their physical boundary geometry.


# ============================================================
# HELPERS
# ============================================================

def lane_key(lane):
    return tuple(lane["lane_id"])


def distance(p1, p2):
    return hypot(
        p1[0] - p2[0],
        p1[1] - p2[1]
    )


def reversed_boundary_error(a, b):
    """
    Compare boundary point sequences in opposite directions.
    """

    if len(a) != len(b):
        return float("inf")

    errors = [
        distance(p1, p2)
        for p1, p2 in zip(a, reversed(b))
    ]

    return max(errors, default=0.0)


def same_physical_geometry(lane_a, lane_b):
    """
    Opposite-direction lanes should have swapped
    left/right boundaries and reversed point order.
    """

    error_left = reversed_boundary_error(
        lane_a["left_boundary"],
        lane_b["right_boundary"]
    )

    error_right = reversed_boundary_error(
        lane_a["right_boundary"],
        lane_b["left_boundary"]
    )

    return max(error_left, error_right)


# ============================================================
# LOAD INPUT
# ============================================================

def load_lanes():

    if not INPUT_FILE.is_file():
        raise FileNotFoundError(INPUT_FILE)

    data = read_json(INPUT_FILE)

    require_dict(data, "classification report")
    require_fields(
        data,
        ("metadata", "summary", "lanes"),
        "classification report",
    )
    require_dict(data["metadata"], "classification report.metadata")
    require_dict(data["summary"], "classification report.summary")
    require_list(data["lanes"], "classification report.lanes")

    lanes = data["lanes"]

    lane_map = {}

    for lane in lanes:

        key = lane_key(lane)

        if key in lane_map:
            raise ValueError(f"Duplicate lane ID: {key}")

        lane_map[key] = lane

    if not lane_map:
        raise ValueError("Classification report contains no lanes")

    return lanes, lane_map


# ============================================================
# BUILD PARKING AREAS
# ============================================================

def discover_parking_pairs(lane_map):

    import re

    parking_ids = {
        key for key, lane in lane_map.items()
        if lane["role"] == "PARKING_SPACE_LANE"
    }

    pattern = re.compile(r"^(\d+P\d+)_([15])_$")

    groups = {}

    for lane_id in parking_ids:
        source, destination, index = lane_id
        match = pattern.fullmatch(source)

        if not match:
            raise ValueError(
                f"Unsupported parking lane source ID: {lane_id}"
            )

        prefix, side = match.groups()
        expected_destination = (
            f"{prefix}_{int(side) + 1}_"
        )

        if destination != expected_destination or index != 0:
            raise ValueError(
                f"Unexpected parking lane ID structure: {lane_id}"
            )

        groups.setdefault(prefix, {})[side] = lane_id

    pairs = []

    for prefix in sorted(
        groups,
        key=lambda value: (
            int(value.split("P")[0]),
            int(value.split("P")[1]),
        ),
    ):
        slots = groups[prefix]

        if set(slots) != {"1", "5"}:
            raise ValueError(
                f"{prefix}: expected exactly side IDs 1 and 5; "
                f"found {sorted(slots)}"
            )

        pairs.append((slots["1"], slots["5"]))

    if len(pairs) * 2 != len(parking_ids):
        raise ValueError(
            "Parking source lane pairing is incomplete"
        )

    return pairs


def build_parking_areas(lane_map):

    areas = []
    used_lane_ids = set()

    pairs = discover_parking_pairs(lane_map)

    for area_index, pair in enumerate(pairs, start=1):

        area_id = f"PARKING_{area_index}"
        first_id, second_id = pair

        if first_id not in lane_map:
            raise KeyError(f"Missing parking lane: {first_id}")

        if second_id not in lane_map:
            raise KeyError(f"Missing parking lane: {second_id}")

        lane_a = lane_map[first_id]
        lane_b = lane_map[second_id]

        if lane_a["role"] != "PARKING_SPACE_LANE":
            raise ValueError(f"Incorrect role: {first_id}")

        if lane_b["role"] != "PARKING_SPACE_LANE":
            raise ValueError(f"Incorrect role: {second_id}")

        geometry_error = same_physical_geometry(
            lane_a,
            lane_b
        )

        if geometry_error > TOLERANCE:
            raise ValueError(
                f"{area_id}: opposite lanes do not match. "
                f"Maximum boundary error = {geometry_error:.4f} m"
            )

        # Use the first lane as canonical geometry.
        # Area polygon: left boundary + reversed right boundary.

        polygon = (
            lane_a["left_boundary"]
            + list(reversed(lane_a["right_boundary"]))
        )

        areas.append({
            "area_id": area_id,
            "source_lane_ids": [
                list(first_id),
                list(second_id)
            ],
            "polygon": polygon,
            "length": lane_a["length"],
            "width": lane_a["width"],
            "geometry_match_error_m": geometry_error,
            "target_type": "Lanelet2_Area",
        })

        used_lane_ids.add(first_id)
        used_lane_ids.add(second_id)

    return areas, used_lane_ids


# ============================================================
# BUILD LANELET CANDIDATES
# ============================================================

def build_lanelet_candidates(lanes, parking_lane_ids):

    candidates = []

    for lane in lanes:

        key = lane_key(lane)

        if key in parking_lane_ids:
            continue

        if lane["role"] not in [
            "MAIN_ROAD",
            "ACCESS_CONNECTOR"
        ]:
            raise ValueError(
                f"Unexpected non-parking role: {lane['role']}"
            )

        candidates.append({
            "source_lane_id": list(key),
            "source_role": lane["role"],
            "target_type": "Lanelet2_Lanelet",
            "centerline": lane["centerline"],
            "left_boundary": lane["left_boundary"],
            "right_boundary": lane["right_boundary"],
            "length": lane["length"],
            "width": lane["width"],
            "lane_type": lane["lane_type"],
            "topology_status": "NOT_ASSIGNED",
        })

    return candidates


# ============================================================
# MAIN
# ============================================================

def main():

    if OUTPUT_FILE.exists():
        raise FileExistsError(
            f"Output already exists: {OUTPUT_FILE}\n"
            "Do not overwrite existing model."
        )

    print("========== LOAD CLASSIFICATION ==========")

    lanes, lane_map = load_lanes()

    print("Total lanes:", len(lanes))

    print("\n========== BUILD PARKING AREAS ==========")

    areas, parking_lane_ids = build_parking_areas(
        lane_map
    )

    for area in areas:

        print(
            area["area_id"],
            "| Source lanes:",
            area["source_lane_ids"],
            "| Geometry error:",
            f'{area["geometry_match_error_m"]:.6f} m'
        )

    print("\n========== BUILD LANELET CANDIDATES ==========")

    lanelets = build_lanelet_candidates(
        lanes,
        parking_lane_ids
    )

    role_counts = {}

    for lanelet in lanelets:

        role = lanelet["source_role"]

        role_counts[role] = (
            role_counts.get(role, 0) + 1
        )

    for role, count in role_counts.items():
        print(f"{role}: {count}")

    # --------------------------------------------------------
    # VALIDATION
    # --------------------------------------------------------

    if not areas:
        raise ValueError("No parking areas were constructed")

    if len(parking_lane_ids) != 2 * len(areas):
        raise ValueError(
            "Each parking area must consume exactly two source lanes"
        )

    if len(lanelets) + len(parking_lane_ids) != len(lanes):
        raise ValueError("Source lane partition failed")

    lanelet_ids = {
        tuple(lanelet["source_lane_id"])
        for lanelet in lanelets
    }

    if lanelet_ids & parking_lane_ids:
        raise ValueError("Lanelet and parking source IDs overlap")

    if len(lanelet_ids) != len(lanelets):
        raise ValueError("Duplicate Lanelet source IDs")

    if lanelet_ids | parking_lane_ids != set(lane_map):
        raise ValueError("Source lane partition is incomplete")

    # --------------------------------------------------------
    # OUTPUT
    # --------------------------------------------------------

    model = {
        "source": "MetaDrive",
        "source_file": str(INPUT_FILE),
        "coordinate_system": "MetaDrive local Cartesian XY",
        "summary": {
            "source_lane_count": len(lanes),
            "lanelet_candidate_count": len(lanelets),
            "parking_area_candidate_count": len(areas),
            "parking_source_lane_count": len(parking_lane_ids),
        },
        "lanelets": lanelets,
        "areas": areas,
        "topology": {
            "status": "NOT_BUILT",
            "description": (
                "Connectivity must be validated separately "
                "before creating Lanelet2 relations."
            )
        }
    }

    write_json_atomic(OUTPUT_FILE, model)

    print("\n========== VALIDATION ==========")
    print("Source lanes:", len(lanes))
    print("Lanelet candidates:", len(lanelets))
    print("Parking areas:", len(areas))
    print("Parking source lanes:", len(parking_lane_ids))
    print("Partition: PASSED")

    print("\n========== OUTPUT ==========")
    print(OUTPUT_FILE)


if __name__ == "__main__":
    main()
