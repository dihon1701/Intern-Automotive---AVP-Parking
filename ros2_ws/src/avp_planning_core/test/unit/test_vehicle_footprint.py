"""Persistent tests for vehicle footprint transformations."""

import math

import pytest

from shapely.geometry import Polygon

from avp_planning_core.models.geometry import Pose2D
from avp_planning_core.models.vehicle import VehicleParameters

from avp_planning_core.kinematics.vehicle_footprint import (
    compute_vehicle_footprint,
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


def as_polygon(boundary):
    return Polygon([
        (point.x, point.y)
        for point in boundary.exterior
    ])


@pytest.mark.parametrize(
    "margin",
    [False, True],
)
@pytest.mark.parametrize(
    "asymmetric",
    [False, True],
)
def test_local_bounds(margin, asymmetric):
    vehicle = make_vehicle(asymmetric)

    footprint = compute_vehicle_footprint(
        Pose2D(0.0, 0.0, 0.0),
        vehicle,
        include_safety_margin=margin,
    )

    m = 0.1 if margin else 0.0

    expected = (
        -1.1 - m,
        -0.948 - m,
        3.79 + m,
        (1.048 if asymmetric else 0.948) + m,
    )

    polygon = as_polygon(footprint)

    assert polygon.bounds == pytest.approx(
        expected,
        abs=1e-9,
    )

    assert polygon.exterior.is_ccw
    assert polygon.is_valid


@pytest.mark.parametrize(
    "yaw",
    [0.0, math.pi / 2, -math.pi / 3, -math.pi],
)
@pytest.mark.parametrize("margin", [False, True])
def test_transformed_footprint(yaw, margin):
    vehicle = make_vehicle(asymmetric=True)

    pose = Pose2D(7.0, -4.0, yaw)

    footprint = compute_vehicle_footprint(
        pose,
        vehicle,
        include_safety_margin=margin,
    )

    polygon = as_polygon(footprint)

    length = (
        vehicle.collision_length
        if margin else vehicle.length
    )

    width = (
        vehicle.collision_width
        if margin else vehicle.width
    )

    assert polygon.area == pytest.approx(
        length * width,
        abs=1e-9,
    )

    dx = vehicle.body_center_offset_x
    dy = vehicle.body_center_offset_y

    expected_x = (
        pose.x + dx * math.cos(yaw)
        - dy * math.sin(yaw)
    )

    expected_y = (
        pose.y + dx * math.sin(yaw)
        + dy * math.cos(yaw)
    )

    assert polygon.centroid.x == pytest.approx(
        expected_x,
        abs=1e-9,
    )

    assert polygon.centroid.y == pytest.approx(
        expected_y,
        abs=1e-9,
    )

    assert polygon.exterior.is_ccw


def test_safety_contains_physical_footprint():
    vehicle = make_vehicle()

    pose = Pose2D(2.0, 3.0, math.pi / 4)

    physical = compute_vehicle_footprint(
        pose,
        vehicle,
        include_safety_margin=False,
    )

    safety = compute_vehicle_footprint(
        pose,
        vehicle,
        include_safety_margin=True,
    )

    assert as_polygon(safety).covers(
        as_polygon(physical)
    )


def test_invalid_margin_flag():
    with pytest.raises(TypeError):
        compute_vehicle_footprint(
            Pose2D(0.0, 0.0, 0.0),
            make_vehicle(),
            include_safety_margin=1,
        )
