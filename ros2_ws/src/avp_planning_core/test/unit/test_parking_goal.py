"""Persistent tests for rear-axle parking goal computation."""

import math

import pytest

from avp_planning_core.models.enums import ParkingMode

from avp_planning_core.models.geometry import (
    Point2D,
    Polygon2D,
)

from avp_planning_core.models.map_context import ParkingArea
from avp_planning_core.models.vehicle import VehicleParameters

from avp_planning_core.map.parking_goal import (
    compute_parking_goal_pose,
)


def make_vehicle(asymmetric=False):
    return VehicleParameters(
        wheel_radius=0.383,
        wheel_width=0.235,
        wheel_base=2.79,
        wheel_tread=1.64,
        front_overhang=1.0,
        rear_overhang=1.1,
        left_overhang=0.228 if asymmetric else 0.128,
        right_overhang=0.128,
        vehicle_height=2.5,
        max_steer_angle=0.7,
        safety_margin=0.1,
    )


def make_parking_area(angle):
    c = math.cos(angle)
    s = math.sin(angle)

    vertices = tuple(
        Point2D(
            10.0 + x * c - y * s,
            20.0 + x * s + y * c,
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
    [0.0, math.pi / 4, -math.pi / 3, math.pi],
)
@pytest.mark.parametrize(
    "mode",
    [ParkingMode.FORWARD, ParkingMode.REVERSE],
)
@pytest.mark.parametrize("asymmetric", [False, True])
def test_goal_body_center_reconstruction(
    angle,
    mode,
    asymmetric,
):
    vehicle = make_vehicle(asymmetric)
    area = make_parking_area(angle)

    if asymmetric:
        assert vehicle.body_center_offset_y == pytest.approx(
            0.05,
            abs=1e-9,
        )

    goal = compute_parking_goal_pose(
        area,
        vehicle,
        mode,
    )

    expected_yaw = angle + math.pi / 2

    if mode is ParkingMode.REVERSE:
        expected_yaw += math.pi

    yaw_error = math.remainder(
        goal.yaw - expected_yaw,
        math.tau,
    )

    assert abs(yaw_error) <= 1e-9

    dx = vehicle.body_center_offset_x
    dy = vehicle.body_center_offset_y

    center_x = (
        goal.x
        + dx * math.cos(goal.yaw)
        - dy * math.sin(goal.yaw)
    )

    center_y = (
        goal.y
        + dx * math.sin(goal.yaw)
        + dy * math.cos(goal.yaw)
    )

    assert center_x == pytest.approx(
        10.0, rel=0.0, abs=1e-9
    )

    assert center_y == pytest.approx(
        20.0, rel=0.0, abs=1e-9
    )


def test_reference_forward_goal():
    goal = compute_parking_goal_pose(
        make_parking_area(0.0),
        make_vehicle(),
        ParkingMode.FORWARD,
    )

    assert goal.x == pytest.approx(10.0)
    assert goal.y == pytest.approx(18.655)


def test_reference_reverse_goal():
    goal = compute_parking_goal_pose(
        make_parking_area(0.0),
        make_vehicle(),
        ParkingMode.REVERSE,
    )

    assert goal.x == pytest.approx(10.0)
    assert goal.y == pytest.approx(21.345)


def test_invalid_parking_mode():
    with pytest.raises(TypeError):
        compute_parking_goal_pose(
            make_parking_area(0.0),
            make_vehicle(),
            1,
        )
