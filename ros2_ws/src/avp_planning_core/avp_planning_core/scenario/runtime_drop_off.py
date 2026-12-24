"""Runtime AVP drop-off definitions and entry validation."""

import math
from dataclasses import dataclass

from shapely.geometry import Polygon

from ..models.geometry import Pose2D


@dataclass(frozen=True, slots=True)
class DropOffZone:

    drop_off_id: str
    lanelet_id: int
    nominal_pose: Pose2D
    polygon: Polygon


DROP_OFF_SPECS = (
    (
        "DROP_OFF_01",
        101,
        Pose2D(3.5, 8.0, 0.0),
    ),
    (
        "DROP_OFF_02",
        205,
        Pose2D(30.5, 12.0, math.pi),
    ),
)


def build_drop_off_zones(repository):

    layer = repository.get_lanelet_map().laneletLayer

    zones = []

    for drop_off_id, lanelet_id, pose in DROP_OFF_SPECS:

        lanelet = layer[lanelet_id]

        polygon = Polygon(
            [(p.x, p.y) for p in lanelet.leftBound]
            + [
                (p.x, p.y)
                for p in reversed(list(lanelet.rightBound))
            ]
        )

        if polygon.is_empty or not polygon.is_valid:
            raise ValueError(
                "Invalid drop-off polygon: " + drop_off_id
            )

        zones.append(
            DropOffZone(
                drop_off_id=drop_off_id,
                lanelet_id=lanelet_id,
                nominal_pose=pose,
                polygon=polygon,
            )
        )

    return tuple(zones)


def validate_drop_off(repository, checker, request):

    start = request.start_state.pose

    if (
        abs(request.start_state.speed_mps)
        > request.configuration.constraints.max_start_speed_mps
    ):
        raise ValueError(
            "DROP_OFF_REJECTED: Vehicle must be stopped"
        )

    footprint = checker.geometry.footprint_polygon(start)

    zones = build_drop_off_zones(repository)

    matched = None

    for zone in zones:

        if not zone.polygon.covers(footprint):
            continue

        heading_error = abs(
            math.remainder(
                start.yaw - zone.nominal_pose.yaw,
                math.tau,
            )
        )

        # The vehicle must face the lane's travel direction.
        if heading_error >= math.pi / 2:
            continue

        matched = zone
        break

    if matched is None:
        raise ValueError(
            "DROP_OFF_REJECTED: "
            "Vehicle footprint or heading outside approved drop-off zones"
        )

    collision = checker.check_pose(start)

    if not collision.is_valid:
        raise ValueError(
            "DROP_OFF_REJECTED: Start pose collision"
        )

    print(
        "Drop-off validation: PASS",
        "| zone:", matched.drop_off_id,
        "| lanelet:", matched.lanelet_id,
        "| start:", start,
        flush=True,
    )

    return matched
