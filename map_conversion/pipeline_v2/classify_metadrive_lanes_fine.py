import os
import re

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
    raise RuntimeError("AVP_CONFIG_FILE is not set")

if not OUTPUT_DIR:
    raise RuntimeError("AVP_OUTPUT_DIR is not set")

PIPELINE_CONFIG = load_config(CONFIG_FILE)

OUTPUT_DIR = os.path.abspath(os.path.expanduser(OUTPUT_DIR))

GEOMETRY_FILE = os.path.join(
    OUTPUT_DIR,
    "metadrive_geometry_fine.json",
)

TOPOLOGY_FILE = os.path.join(
    OUTPUT_DIR,
    "metadrive_topology_report_fine.json",
)

OUTPUT_FILE = os.path.join(
    OUTPUT_DIR,
    "metadrive_lane_classification_fine.json",
)


# ============================================================
# LANE ROLE DEFINITIONS
# ============================================================

BASE_MAIN_ROAD = {
    (">", ">>", 0),
    ("->>", "->", 0),
    (">>", ">>>", 0),
    ("->>>", "->>", 0),
}


def build_classification_sets(map_config, lane_ids):
    blocks = map_config["config"]

    parking_indices = [
        index
        for index, block in enumerate(blocks)
        if block["id"] == "P"
    ]

    require(
        parking_indices,
        "Map config must contain at least one ParkingLot block",
    )

    require(
        parking_indices[0] == 1,
        "Current classifier supports I -> P as the initial block sequence",
    )

    for previous, current in zip(
        parking_indices,
        parking_indices[1:],
    ):
        require(
            current == previous + 1,
            "Current classifier supports only consecutive ParkingLot blocks",
        )

    main_road = set(BASE_MAIN_ROAD)
    parking_space = set()

    parking_prefixes = {
        f"{index}P"
        for index in parking_indices
    }

    for position, block_index in enumerate(parking_indices):
        prefix = f"{block_index}P"

        if position == 0:
            main_road.update({
                (">>>", f"{prefix}0_0_", 0),
                (f"-{prefix}0_0_", "->>>", 0),
            })
        else:
            previous_prefix = f"{parking_indices[position - 1]}P"

            main_road.update({
                (
                    f"{previous_prefix}0_1_",
                    f"{prefix}0_0_",
                    0,
                ),
                (
                    f"-{prefix}0_0_",
                    f"-{previous_prefix}0_1_",
                    0,
                ),
            })

        main_road.update({
            (f"{prefix}0_0_", f"{prefix}0_1_", 0),
            (f"-{prefix}0_1_", f"-{prefix}0_0_", 0),
        })

    parking_pattern = re.compile(
        r"^(\d+P)(\d+)_([15])_$"
    )

    for lane_id in lane_ids:
        source, destination, _ = lane_id
        match = parking_pattern.fullmatch(source)

        if not match:
            continue

        prefix, slot, side = match.groups()

        if prefix not in parking_prefixes:
            continue

        expected_destination = (
            f"{prefix}{slot}_{int(side) + 1}_"
        )

        if destination == expected_destination:
            parking_space.add(lane_id)

    require(
        main_road.issubset(lane_ids),
        f"Unknown MAIN_ROAD lane IDs: {main_road - lane_ids}",
    )

    require(
        parking_space,
        "No PARKING_SPACE_LANE IDs detected",
    )

    require(
        parking_space.issubset(lane_ids),
        f"Unknown PARKING_SPACE_LANE IDs: {parking_space - lane_ids}",
    )

    require(
        not (main_road & parking_space),
        "MAIN_ROAD and PARKING_SPACE_LANE sets overlap",
    )

    return main_road, parking_space


def classify_lane(lane_id, main_road, parking_space):
    if lane_id in main_road:
        return "MAIN_ROAD"

    if lane_id in parking_space:
        return "PARKING_SPACE_LANE"

    return "ACCESS_CONNECTOR"


# ============================================================
# MAIN
# ============================================================

def main():

    if os.path.exists(OUTPUT_FILE):
        raise FileExistsError(
            f"Output already exists: {OUTPUT_FILE}"
        )

    for input_path in [GEOMETRY_FILE, TOPOLOGY_FILE]:
        if not os.path.isfile(input_path):
            raise FileNotFoundError(input_path)

    geometry = read_json(GEOMETRY_FILE)
    topology = read_json(TOPOLOGY_FILE)

    require_fields(
        geometry,
        ("metadata", "lanes"),
        "geometry dataset",
    )

    require_dict(
        geometry["metadata"],
        "geometry metadata",
    )

    lanes = require_list(
        geometry["lanes"],
        "geometry lanes",
    )

    require_fields(
        topology,
        ("summary",),
        "topology report",
    )

    topology_summary = require_dict(
        topology["summary"],
        "topology summary",
    )

    require_fields(
        topology_summary,
        ("geometry_lane_count",),
        "topology summary",
    )

    topology_count = topology_summary["geometry_lane_count"]

    require(
        type(topology_count) is int and topology_count > 0,
        "topology summary geometry_lane_count must be a positive integer",
    )

    require(
        len(lanes) == topology_count,
        "Geometry and topology lane counts do not match",
    )

    lane_ids = set()

    for index, lane in enumerate(lanes):
        lane = require_dict(
            lane,
            f"geometry.lanes[{index}]",
        )

        require_fields(
            lane,
            ("lane_id",),
            f"geometry.lanes[{index}]",
        )

        lane_id = require_list(
            lane["lane_id"],
            f"geometry.lanes[{index}].lane_id",
        )

        require(
            len(lane_id) == 3,
            f"geometry.lanes[{index}].lane_id must contain 3 elements",
        )

        lane_ids.add(tuple(lane_id))

    if len(lane_ids) != len(lanes):
        raise ValueError("Duplicate lane IDs detected")

    main_road_ids, parking_space_ids = build_classification_sets(
        PIPELINE_CONFIG["map"],
        lane_ids,
    )

    classified = []

    for lane in lanes:
        lane_id = tuple(lane["lane_id"])
        role = classify_lane(
            lane_id,
            main_road_ids,
            parking_space_ids,
        )

        item = dict(lane)

        # Keep original role separately for traceability.
        item["source_role"] = item.get("role")

        item["role"] = role

        if role == "MAIN_ROAD":
            item["classification_basis"] = (
                "Explicit lane ID mapping: main road"
            )

        elif role == "PARKING_SPACE_LANE":
            item["classification_basis"] = (
                "Explicit lane ID mapping: parking-space "
                "travel direction"
            )

        else:
            item["classification_basis"] = (
                "Remaining lane after main-road and "
                "parking-space classification; "
                "connector subtype not yet determined"
            )

        classified.append(item)

    # ========================================================
    # VALIDATE PARTITION
    # ========================================================

    counts = {
        "MAIN_ROAD": 0,
        "PARKING_SPACE_LANE": 0,
        "ACCESS_CONNECTOR": 0,
    }

    for lane in classified:
        counts[lane["role"]] += 1

    if sum(counts.values()) != len(lanes):
        raise ValueError("Classification count mismatch")

    report = {
        "metadata": {
            "source_geometry_file": GEOMETRY_FILE,
            "source_topology_file": TOPOLOGY_FILE,
            "lane_count": len(classified),
            "classification_level": "LEVEL_1",
            "note": (
                "ACCESS_CONNECTOR is a broad provisional "
                "category. Connector subtypes require "
                "further analysis."
            )
        },
        "summary": counts,
        "lanes": classified
    }

    write_json_atomic(OUTPUT_FILE, report)

    # ========================================================
    # PRINT RESULTS
    # ========================================================

    print("========== CLASSIFICATION SUMMARY ==========")

    for role, count in counts.items():
        print(f"{role}: {count}")

    print("\n========== LANE CLASSIFICATION ==========")

    for lane in classified:
        lane_id = lane["lane_id"]

        print(
            f"{str(lane_id):45s} "
            f"| {lane['role']}"
        )

    print("\n========== VALIDATION ==========")
    print("Total lanes:", len(classified))
    print("Unique lane IDs:", len(lane_ids))
    print("Classification partition: PASSED")

    print("\n========== REPORT SAVED ==========")
    print(OUTPUT_FILE)


if __name__ == "__main__":
    main()
