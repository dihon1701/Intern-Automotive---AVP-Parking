"""Persistent tests for full safety-footprint containment."""

import math

import pytest

from avp_planning_core.models.enums import ParkingMode

from avp_planning_core.models.geometry import (
    Point2D,
    Polygon2D,
    Pose2D,
)

from avp_planning_core.models.map_context import ParkingArea
from avp_planning_core.models.vehicle import VehicleParameters

from avp_planning_core.map.parking_goal import (
    compute_parking_goal_pose,
)

from avp_planning_core.map.parking_footprint import (
    validate_parking_footprint,
)

from avp_planning_core.kinematics.vehicle_footprint import (
    compute_vehicle_footprint,
)


def make_vehicle():
    return VehicleParameters(
        wheel_radius=0.383,
        wheel_width=0.235,
        wheel_base=2.79,
        wheel_tread=1.64,
        front_overhang=1.0,
        rear_overhang=1.1,
        left_overhang=0.128,
        right_overhang=0.128,
        vehicle_height=2.5,
        max_steer_angle=0.7,
        safety_margin=0.1,
    )


def make_area(angle=0.0):
    c = math.cos(angle)
    s = math.sin(angle)

    vertices = tuple(
        Point2D(
            x * c - y * s,
            x * s + y * c,
        )
        for x, y in (
            (-1.5, -3.0),
            (1.5, -3.0),
            (1.5, 3.0),
            (-1.5, 3.0),
        )
    )

    return ParkingArea(
        area_id=1001,
        parking_id="P01",
        boundary=Polygon2D(vertices),
        entrance=vertices[:2],
        inward_yaw=math.remainder(
            angle + math.pi / 2,
            math.tau,
        ),
        approach_lanelet_ids=(101,),
    )


@pytest.mark.parametrize(
    "angle",
    [0.0, math.pi / 4, -math.pi / 3],
)
@pytest.mark.parametrize(
    "mode",
    [ParkingMode.FORWARD, ParkingMode.REVERSE],
)
def test_goal_containment(angle, mode):
    vehicle = make_vehicle()
    area = make_area(angle)

    goal = compute_parking_goal_pose(
        area,
        vehicle,
        mode,
    )

    assert validate_parking_footprint(
        area,
        goal,
        vehicle,
    )


@pytest.mark.parametrize(
    "dx,dy,dyaw,expected",
    [
        (0.0, 0.0, 0.0, True),
        (0.451, 0.0, 0.0, True),
        (0.453, 0.0, 0.0, False),
        (-0.453, 0.0, 0.0, False),
        (0.0, 0.454, 0.0, True),
        (0.0, 0.456, 0.0, False),
        (0.0, -0.456, 0.0, False),
        (0.0, 0.0, math.pi / 2, False),
        (10.0, 10.0, 0.0, False),
    ],
)
def test_containment_limits(dx, dy, dyaw, expected):
    vehicle = make_vehicle()
    area = make_area()

    goal = compute_parking_goal_pose(
        area,
        vehicle,
        ParkingMode.FORWARD,
    )

    pose = Pose2D(
        goal.x + dx,
        goal.y + dy,
        goal.yaw + dyaw,
    )

    assert validate_parking_footprint(
        area,
        pose,
        vehicle,
    ) is expected


def test_exact_boundary_contact():
    vehicle = make_vehicle()
    pose = Pose2D(0.0, 0.0, 0.0)

    boundary = compute_vehicle_footprint(
        pose,
        vehicle,
    )

    area = ParkingArea(
        area_id=1001,
        parking_id="P01",
        boundary=boundary,
        entrance=boundary.exterior[:2],
        inward_yaw=math.pi / 2,
        approach_lanelet_ids=(101,),
    )

    assert validate_parking_footprint(
        area,
        pose,
        vehicle,
    )

    shifted = Pose2D(0.0, 1e-7, 0.0)

    assert not validate_parking_footprint(
        area,
        shifted,
        vehicle,
    )
