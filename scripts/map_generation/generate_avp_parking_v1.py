#!/usr/bin/env python3
"""Generate the approved AVP Parking Map V1 directly in Lanelet2."""

import argparse
import hashlib
import tempfile
from pathlib import Path

from lanelet2.core import (
    Area,
    AttributeMap,
    Lanelet,
    LaneletMap,
    LineString3d,
    Point3d,
)

from lanelet2.io import Origin, write
from lanelet2.projection import LocalCartesianProjector


# ============================================================
# 1. Approved map design constants
# ============================================================

MAP_ID = "avp_parking_v1"
MAP_VERSION = "1.0.0"

ORIGIN_LATITUDE = 0.0
ORIGIN_LONGITUDE = 0.0
ORIGIN_ALTITUDE = 0.0

MAP_LENGTH = 34.0
MAP_WIDTH = 20.0

PARKING_WIDTH = 3.0
PARKING_LENGTH = 6.0

ROAD_X_BREAKS = (
    0.0,
    8.0,
    14.0,
    20.0,
    26.0,
    34.0,
)

POINT_ID_START = 10000
POINT_ID_END = 19999

LINESTRING_ID_START = 20000
LINESTRING_ID_END = 29999

ROAD_ATTRIBUTES = {
    "subtype": "road",
    "location": "urban",
    "one_way": "yes",
    "participant:vehicle": "yes",
}


# ============================================================
# 2. Attribute helper
# ============================================================

def make_attributes(values):
    attributes = AttributeMap()

    for key, value in values.items():
        attributes[key] = str(value)

    return attributes


# ============================================================
# 3. Primitive factory
# ============================================================

class PrimitiveFactory:
    """Allocate deterministic IDs and reuse shared geometry."""

    def __init__(self):
        self.next_point_id = POINT_ID_START
        self.next_linestring_id = LINESTRING_ID_START

        self.point_cache = {}
        self.linestring_cache = {}

    def get_or_create_point(self, x, y, z=0.0):
        key = (
            float(x),
            float(y),
            float(z),
        )

        if key in self.point_cache:
            return self.point_cache[key]

        if self.next_point_id > POINT_ID_END:
            raise RuntimeError("Point ID range exhausted")

        point = Point3d(
            self.next_point_id,
            key[0],
            key[1],
            key[2],
        )

        self.next_point_id += 1
        self.point_cache[key] = point

        return point

    def create_linestring(
        self,
        coordinates,
        attributes=None,
        reuse=False,
    ):
        attributes = dict(attributes or {})

        points = [
            self.get_or_create_point(*coordinate)
            for coordinate in coordinates
        ]

        if len(points) < 2:
            raise ValueError(
                "LineString requires at least two points"
            )

        point_ids = tuple(point.id for point in points)

        attribute_key = tuple(
            sorted(attributes.items())
        )

        key = (point_ids, attribute_key)

        reverse_key = (
            tuple(reversed(point_ids)),
            attribute_key,
        )

        if reuse:
            if key in self.linestring_cache:
                return self.linestring_cache[key]

            if reverse_key in self.linestring_cache:
                return self.linestring_cache[
                    reverse_key
                ].invert()

        if self.next_linestring_id > LINESTRING_ID_END:
            raise RuntimeError(
                "LineString ID range exhausted"
            )

        linestring = LineString3d(
            self.next_linestring_id,
            points,
            make_attributes(attributes),
        )

        self.next_linestring_id += 1

        if reuse:
            self.linestring_cache[key] = linestring

        return linestring


# ============================================================
# 4. Road Lanelet builder
# ============================================================

def build_road_lanelets(factory):
    lanelets = []

    for index in range(5):
        x0 = ROAD_X_BREAKS[index]
        x1 = ROAD_X_BREAKS[index + 1]

        # Shared center boundary, eastbound orientation.
        center_boundary = factory.create_linestring(
            [
                (x0, 10.0),
                (x1, 10.0),
            ],
            {
                "type": "line_thin",
                "subtype": "solid",
            },
            reuse=True,
        )

        # Eastbound outer boundary.
        south_boundary = factory.create_linestring(
            [
                (x0, 6.0),
                (x1, 6.0),
            ],
            {
                "type": "virtual",
            },
            reuse=True,
        )

        # Westbound outer boundary.
        north_boundary = factory.create_linestring(
            [
                (x1, 14.0),
                (x0, 14.0),
            ],
            {
                "type": "virtual",
            },
            reuse=True,
        )

        # Eastbound Lanelet.
        eastbound = Lanelet(
            101 + index,
            center_boundary,
            south_boundary,
            make_attributes(ROAD_ATTRIBUTES),
        )

        east_centerline = factory.create_linestring(
            [
                (x0, 8.0),
                (x1, 8.0),
            ]
        )

        eastbound.centerline = east_centerline

        # Westbound Lanelet.
        westbound = Lanelet(
            201 + index,
            center_boundary.invert(),
            north_boundary,
            make_attributes(ROAD_ATTRIBUTES),
        )

        west_centerline = factory.create_linestring(
            [
                (x1, 12.0),
                (x0, 12.0),
            ]
        )

        westbound.centerline = west_centerline

        lanelets.extend(
            [eastbound, westbound]
        )

    return lanelets


# ============================================================
# 5. Rectangle Area helper
# ============================================================

def build_rectangle_area(
    factory,
    area_id,
    x_min,
    x_max,
    y_min,
    y_max,
    area_attributes,
    entrance_side=None,
    parking_id=None,
):
    if not x_min < x_max:
        raise ValueError("Invalid rectangle x bounds")

    if not y_min < y_max:
        raise ValueError("Invalid rectangle y bounds")

    # Clockwise outer boundary.
    #
    # NW -------- NE
    # |            |
    # SW -------- SE
    #
    # SW -> NW -> NE -> SE -> SW

    corners = (
        (x_min, y_min),
        (x_min, y_max),
        (x_max, y_max),
        (x_max, y_min),
    )

    side_names = (
        "west",
        "north",
        "east",
        "south",
    )

    outer_bound = []

    for index, side in enumerate(side_names):
        start = corners[index]
        end = corners[(index + 1) % 4]

        attributes = {
            "type": "virtual",
        }

        if side == entrance_side:
            if parking_id is None:
                raise ValueError(
                    "Parking entrance requires parking_id"
                )

            attributes.update({
                "avp:role": "parking_entrance",
                "avp:parking_id": parking_id,
            })

        boundary = factory.create_linestring(
            [start, end],
            attributes,
            reuse=True,
        )

        outer_bound.append(boundary)

    return Area(
        area_id,
        outer_bound,
        [],
        make_attributes(area_attributes),
    )


# ============================================================
# 6. Parking Area builder
# ============================================================

def build_parking_areas(factory):
    parking_areas = []

    for row_index in range(2):
        for column_index in range(6):

            parking_number = (
                row_index * 6 + column_index + 1
            )

            parking_id = f"P{parking_number:02d}"

            area_id = 1000 + parking_number

            x_min = (
                8.0
                + column_index * PARKING_WIDTH
            )

            x_max = x_min + PARKING_WIDTH

            if row_index == 0:
                # North parking row.
                y_min = 14.0
                y_max = 20.0
                entrance_side = "south"

            else:
                # South parking row.
                y_min = 0.0
                y_max = 6.0
                entrance_side = "north"

            approach_group = column_index // 2

            approach_ids = (
                101 + approach_group,
                102 + approach_group,
                202 + approach_group,
                203 + approach_group,
            )

            approach_text = ",".join(
                str(value)
                for value in approach_ids
            )

            attributes = {
                "subtype": "parking",
                "avp:role": "parking_area",
                "avp:parking_id": parking_id,
                "avp:approach_lanelet_ids": approach_text,
            }

            area = build_rectangle_area(
                factory=factory,
                area_id=area_id,
                x_min=x_min,
                x_max=x_max,
                y_min=y_min,
                y_max=y_max,
                area_attributes=attributes,
                entrance_side=entrance_side,
                parking_id=parking_id,
            )

            parking_areas.append(area)

    return parking_areas


# ============================================================
# 7. Maneuver Area builder
# ============================================================

def build_maneuver_areas(factory):
    definitions = (
        (
            2001,
            "main_aisle",
            0.0, 34.0,
            6.0, 14.0,
        ),
        (
            2002,
            "west_end",
            0.0, 8.0,
            0.0, 20.0,
        ),
        (
            2003,
            "east_end",
            26.0, 34.0,
            0.0, 20.0,
        ),
    )

    maneuver_areas = []

    for (
        area_id,
        region_id,
        x_min,
        x_max,
        y_min,
        y_max,
    ) in definitions:

        attributes = {
            "avp:role": "maneuver_area",
            "avp:region_id": region_id,
        }

        area = build_rectangle_area(
            factory=factory,
            area_id=area_id,
            x_min=x_min,
            x_max=x_max,
            y_min=y_min,
            y_max=y_max,
            area_attributes=attributes,
        )

        maneuver_areas.append(area)

    return maneuver_areas


# ============================================================
# 8. LaneletMap assembly
# ============================================================

def build_lanelet_map():
    factory = PrimitiveFactory()

    road_lanelets = build_road_lanelets(factory)

    parking_areas = build_parking_areas(factory)

    maneuver_areas = build_maneuver_areas(factory)

    lanelet_map = LaneletMap()

    for lanelet in road_lanelets:
        lanelet_map.add(lanelet)

    for area in parking_areas:
        lanelet_map.add(area)

    for area in maneuver_areas:
        lanelet_map.add(area)

    return lanelet_map


# ============================================================
# 9. Projection and OSM serialization
# ============================================================

def make_projector():
    origin = Origin(
        ORIGIN_LATITUDE,
        ORIGIN_LONGITUDE,
        ORIGIN_ALTITUDE,
    )

    return LocalCartesianProjector(origin)


def write_map(lanelet_map, output_path):
    output_path = Path(output_path).expanduser().resolve()

    if output_path.suffix.lower() != ".osm":
        raise ValueError("Output must use the .osm extension")

    if output_path.exists():
        raise FileExistsError(
            f"Refusing to overwrite: {output_path}"
        )

    output_path.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    projector = make_projector()

    # Serialize to a temporary file first.
    # Only create the requested output after serialization.
    with tempfile.TemporaryDirectory(
        prefix="avp_map_generation_"
    ) as directory:

        temporary_path = (
            Path(directory) / "generated_map.osm"
        )

        write(
            str(temporary_path),
            lanelet_map,
            projector,
        )

        data = temporary_path.read_bytes()

        if not data:
            raise RuntimeError(
                "Generated OSM file is empty"
            )

        with output_path.open("xb") as stream:
            stream.write(data)

    return output_path


# ============================================================
# 10. Command-line interface
# ============================================================

def main():
    parser = argparse.ArgumentParser(
        description="Generate AVP Parking Map V1"
    )

    parser.add_argument(
        "--output",
        type=Path,
        required=True,
        help="New output OSM path; overwrite is prohibited",
    )

    args = parser.parse_args()

    print("=" * 48)
    print("AVP PARKING MAP V1 GENERATOR")
    print("=" * 48)

    print("Map ID:", MAP_ID)
    print("Map version:", MAP_VERSION)
    print("Projection: Local Cartesian")
    print("Map dimensions:", MAP_LENGTH, "x", MAP_WIDTH)

    lanelet_map = build_lanelet_map()

    print("\nMap inventory:")
    print("Points:", len(lanelet_map.pointLayer))
    print("LineStrings:", len(lanelet_map.lineStringLayer))
    print("Lanelets:", len(lanelet_map.laneletLayer))
    print("Areas:", len(lanelet_map.areaLayer))

    output_path = write_map(
        lanelet_map,
        args.output,
    )

    print("\nOSM generation: SUCCESS")
    print("Output:", output_path)
    print("Bytes:", output_path.stat().st_size)
    print(
        "SHA256:",
        hashlib.sha256(
            output_path.read_bytes()
        ).hexdigest(),
    )


if __name__ == "__main__":
    main()
