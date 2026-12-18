import json
import math
import os
from datetime import datetime, timezone

import numpy as np

from metadrive import MetaDriveEnv


# ============================================================
# CONFIGURATION
# ============================================================

from config_loader import load_config
from io_utils import write_json_atomic
from validation import (
    require,
    require_dict,
    require_fields,
    require_finite_number,
    require_list,
)


CONFIG_FILE = os.environ.get("AVP_CONFIG_FILE")
OUTPUT_DIR = os.environ.get("AVP_OUTPUT_DIR")

if not CONFIG_FILE:
    raise RuntimeError("AVP_CONFIG_FILE is not set")

if not OUTPUT_DIR:
    raise RuntimeError("AVP_OUTPUT_DIR is not set")

PIPELINE_CONFIG = load_config(CONFIG_FILE)

OUTPUT_FILE = os.path.join(
    os.path.abspath(os.path.expanduser(OUTPUT_DIR)),
    "metadrive_geometry_fine.json",
)

SAMPLING_INTERVAL = PIPELINE_CONFIG["geometry"]["sampling_interval"]


MAP_CONFIG = PIPELINE_CONFIG["map"]


# ============================================================
# GEOMETRY EXTRACTION
# ============================================================

def sample_lane(lane, lateral):
    """
    Sample a lane geometry from start to end.

    Includes both endpoints.
    Maximum spacing between adjacent samples <= interval.
    """

    sample_count = max(
        2,
        math.ceil(lane.length / SAMPLING_INTERVAL) + 1
    )

    s_values = np.linspace(
        0.0,
        lane.length,
        sample_count
    )

    points = np.asarray([
        lane.position(float(s), float(lateral))
        for s in s_values
    ], dtype=float)

    return points


def extract_lane(start_node, end_node, lane_index, lane):
    """
    Extract geometry and metadata for one MetaDrive lane.
    """

    lane_id = [
        str(start_node),
        str(end_node),
        int(lane_index)
    ]

    centerline = sample_lane(lane, 0.0)

    left_boundary = sample_lane(
        lane,
        -lane.width / 2.0
    )

    right_boundary = sample_lane(
        lane,
        lane.width / 2.0
    )

    heading_start = float(lane.heading_theta_at(0.0))
    heading_end = float(lane.heading_theta_at(lane.length))

    return {
        "lane_id": lane_id,
        "lane_type": type(lane).__name__,
        "length": float(lane.length),
        "width": float(lane.width),

        "start": [
            float(lane.start[0]),
            float(lane.start[1])
        ],

        "end": [
            float(lane.end[0]),
            float(lane.end[1])
        ],

        "heading_start_rad": heading_start,
        "heading_end_rad": heading_end,

        "centerline": centerline.tolist(),
        "left_boundary": left_boundary.tolist(),
        "right_boundary": right_boundary.tolist(),

        "successors": [],
        "predecessors": [],

        "role": "UNCLASSIFIED"
    }


# ============================================================
# DATA VALIDATION
# ============================================================

def validate_metadata(metadata):
    """
    Validate common metadata fields in the geometry dataset.
    """

    required_fields = [
        "source",
        "map_type",
        "coordinate_system",
        "coordinate_unit",
        "sampling_method",
        "sampling_interval_max",
        "lane_count",
        "generated_at_utc",
        "map_config",
    ]

    require_fields(metadata, required_fields, "metadata")

    for field in (
        "source",
        "map_type",
        "coordinate_system",
        "coordinate_unit",
        "sampling_method",
        "generated_at_utc",
    ):
        require(
            isinstance(metadata[field], str)
            and bool(metadata[field].strip()),
            f"metadata.{field} must be a non-empty string",
        )

    require_finite_number(
        metadata["sampling_interval_max"],
        "metadata.sampling_interval_max",
        positive=True,
    )

    require(
        type(metadata["lane_count"]) is int
        and metadata["lane_count"] > 0,
        "metadata.lane_count must be a positive integer",
    )

    require_dict(metadata["map_config"], "metadata.map_config")

    return True


def validate_lane(lane_data):
    """
    Validate extracted lane data before writing JSON.
    """

    required_fields = [
        "lane_id",
        "lane_type",
        "length",
        "width",
        "centerline",
        "left_boundary",
        "right_boundary",
    ]

    for field in required_fields:
        if field not in lane_data:
            raise ValueError(
                f"Missing field: {field}"
            )

    for field in [
        "centerline",
        "left_boundary",
        "right_boundary"
    ]:
        points = np.asarray(
            lane_data[field],
            dtype=float
        )

        if points.ndim != 2 or points.shape[1] != 2:
            raise ValueError(
                f"Invalid geometry shape: {field}"
            )

        if len(points) < 2:
            raise ValueError(
                f"Insufficient points: {field}"
            )

        if not np.isfinite(points).all():
            raise ValueError(
                f"NaN/Inf detected in {field}"
            )

    if lane_data["length"] <= 0:
        raise ValueError("Invalid lane length")

    if lane_data["width"] <= 0:
        raise ValueError("Invalid lane width")


def validate_dataset(dataset):
    require_fields(
        dataset,
        ("metadata", "lanes"),
        "dataset",
    )

    metadata = dataset["metadata"]
    lanes = require_list(dataset["lanes"], "dataset.lanes")

    validate_metadata(metadata)

    require(
        len(lanes) > 0,
        "Dataset must contain at least one lane",
    )

    require(
        metadata["lane_count"] == len(lanes),
        "metadata.lane_count does not match actual lane count",
    )

    for lane in lanes:
        validate_lane(lane)

    lane_ids = [
        tuple(lane["lane_id"])
        for lane in lanes
    ]

    require(
        len(set(lane_ids)) == len(lane_ids),
        "Duplicate lane IDs detected",
    )

    return True


# ============================================================
# MAIN
# ============================================================

def main():

    if os.path.exists(OUTPUT_FILE):
        raise FileExistsError(
            f"Output already exists: {OUTPUT_FILE}"
        )

    env = MetaDriveEnv({
        "use_render": False,
        "traffic_density": 0,
        "log_level": 50,
        "map_config": MAP_CONFIG,
    })

    try:
        print("===== INITIALIZING METADRIVE =====")

        env.reset()

        network = env.current_map.road_network

        print("Map type:", type(env.current_map).__name__)

        lanes = []

        print("\n===== EXTRACTING LANES =====")

        for start_node, destinations in network.graph.items():
            for end_node, lane_list in destinations.items():

                for lane_index, lane in enumerate(lane_list):

                    lane_data = extract_lane(
                        start_node,
                        end_node,
                        lane_index,
                        lane
                    )

                    validate_lane(lane_data)

                    lanes.append(lane_data)

                    print(
                        f"OK | {lane_data['lane_id']} | "
                        f"{lane_data['lane_type']} | "
                        f"L={lane_data['length']:.3f} m | "
                        f"W={lane_data['width']:.3f} m | "
                        f"points={len(lane_data['centerline'])}"
                    )

        dataset = {
            "metadata": {
                "source": "MetaDrive",
                "map_type": type(env.current_map).__name__,
                "coordinate_system": "local_xy",
                "coordinate_unit": "meter",
                "sampling_method": "uniform_arc_length",
                "sampling_interval_max": SAMPLING_INTERVAL,
                "lane_count": len(lanes),
                "generated_at_utc": datetime.now(
                    timezone.utc
                ).isoformat(),
                "map_config": MAP_CONFIG,
            },

            "lanes": lanes
        }

        print("\n===== VALIDATING DATASET =====")

        validate_dataset(dataset)

        print("Lane count:", len(lanes))
        print("Unique lane IDs:", len({
            tuple(lane["lane_id"])
            for lane in lanes
        }))
        print("Dataset validation: PASSED")

        write_json_atomic(OUTPUT_FILE, dataset)

        print("\n===== EXPORT COMPLETE =====")
        print("Output:", OUTPUT_FILE)
        print("File size:", os.path.getsize(OUTPUT_FILE), "bytes")

    finally:
        env.close()
        print("\nEnvironment closed.")


if __name__ == "__main__":
    main()
