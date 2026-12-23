"""Unit tests for AVP vehicle data models."""

import math

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.enums import MovementDirection
from avp_planning_core.models.geometry import Pose2D

from avp_planning_core.models.vehicle import (
    VehicleParameters,
    VehicleState,
)


@pytest.fixture
def vehicle():
    """Reference vehicle configuration."""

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
        max_steer_angle=0.70,
        safety_margin=0.10,
    )


def test_vehicle_dimensions(vehicle):

    assert vehicle.length == pytest.approx(4.89)
    assert vehicle.width == pytest.approx(1.896)


def test_turning_limits(vehicle):

    expected_radius = 2.79 / math.tan(0.70)
    expected_curvature = math.tan(0.70) / 2.79

    assert vehicle.min_turning_radius == pytest.approx(
        expected_radius
    )

    assert vehicle.max_curvature == pytest.approx(
        expected_curvature
    )

    assert (
        vehicle.min_turning_radius
        * vehicle.max_curvature
    ) == pytest.approx(1.0)


def test_body_center_offset(vehicle):

    assert vehicle.body_center_offset_x == pytest.approx(
        1.345
    )

    assert vehicle.body_center_offset_y == pytest.approx(
        0.0
    )


def test_asymmetric_body_center(vehicle):

    updated = replace(
        vehicle,
        left_overhang=0.20,
        right_overhang=0.10,
    )

    assert updated.body_center_offset_y == pytest.approx(
        0.05
    )


def test_collision_dimensions(vehicle):

    assert vehicle.collision_length == pytest.approx(
        5.09
    )

    assert vehicle.collision_width == pytest.approx(
        2.096
    )


def test_zero_safety_margin(vehicle):

    updated = replace(
        vehicle,
        safety_margin=0.0,
    )

    assert updated.collision_length == updated.length
    assert updated.collision_width == updated.width


@pytest.mark.parametrize(
    "field,value",
    [
        ("wheel_base", 0.0),
        ("wheel_radius", -1.0),
        ("wheel_width", 0.0),
        ("wheel_tread", -1.0),
        ("vehicle_height", 0.0),
        ("front_overhang", -0.1),
        ("rear_overhang", -0.1),
        ("left_overhang", -0.1),
        ("right_overhang", -0.1),
        ("safety_margin", -0.1),
        ("max_steer_angle", 0.0),
        ("max_steer_angle", -0.1),
        ("max_steer_angle", math.pi / 2),
        ("max_steer_angle", math.pi),
        ("wheel_base", math.nan),
        ("wheel_base", math.inf),
    ],
)
def test_invalid_vehicle_values(
    vehicle, field, value
):

    with pytest.raises(ValueError):
        replace(vehicle, **{field: value})


@pytest.mark.parametrize(
    "value",
    [True, "2.79", None],
)
def test_invalid_vehicle_types(vehicle, value):

    with pytest.raises(TypeError):
        replace(vehicle, wheel_base=value)


def test_invalid_derived_dimensions(vehicle):

    with pytest.raises(ValueError):
        replace(
            vehicle,
            wheel_base=1e308,
            front_overhang=1e308,
        )


def test_vehicle_parameters_immutable(vehicle):

    with pytest.raises(FrozenInstanceError):
        vehicle.wheel_base = 3.0


@pytest.mark.parametrize(
    "speed,direction",
    [
        (1.5, MovementDirection.FORWARD),
        (0.0, MovementDirection.STATIONARY),
        (-1.5, MovementDirection.REVERSE),
        (0.005, MovementDirection.FORWARD),
        (-0.005, MovementDirection.REVERSE),
    ],
)
def test_valid_vehicle_state(speed, direction):

    pose = Pose2D(
        x=10.0,
        y=5.0,
        yaw=0.3,
    )

    state = VehicleState(
        pose=pose,
        speed_mps=speed,
        direction=direction,
    )

    assert state.pose == pose
    assert state.speed_mps == speed
    assert state.direction is direction


@pytest.mark.parametrize(
    "speed,direction",
    [
        (1.0, MovementDirection.REVERSE),
        (-1.0, MovementDirection.FORWARD),
        (0.0, MovementDirection.FORWARD),
        (0.0, MovementDirection.REVERSE),
        (1.0, MovementDirection.STATIONARY),
        (-1.0, MovementDirection.STATIONARY),
    ],
)
def test_inconsistent_vehicle_state(
    speed, direction
):

    with pytest.raises(ValueError):
        VehicleState(
            pose=Pose2D(0.0, 0.0, 0.0),
            speed_mps=speed,
            direction=direction,
        )


@pytest.mark.parametrize(
    "speed",
    [math.nan, math.inf, -math.inf],
)
def test_invalid_speed(speed):

    with pytest.raises(ValueError):
        VehicleState(
            pose=Pose2D(0.0, 0.0, 0.0),
            speed_mps=speed,
            direction=MovementDirection.STATIONARY,
        )


def test_invalid_speed_type():

    with pytest.raises(TypeError):
        VehicleState(
            pose=Pose2D(0.0, 0.0, 0.0),
            speed_mps=True,
            direction=MovementDirection.FORWARD,
        )


def test_invalid_pose_type():

    with pytest.raises(TypeError):
        VehicleState(
            pose=(0.0, 0.0, 0.0),
            speed_mps=0.0,
            direction=MovementDirection.STATIONARY,
        )


def test_invalid_direction_type():

    with pytest.raises(TypeError):
        VehicleState(
            pose=Pose2D(0.0, 0.0, 0.0),
            speed_mps=1.0,
            direction=1,
        )


def test_reverse_preserves_vehicle_heading():

    pose = Pose2D(0.0, 0.0, math.pi / 4)

    state = VehicleState(
        pose=pose,
        speed_mps=-1.0,
        direction=MovementDirection.REVERSE,
    )

    assert state.pose.yaw == pytest.approx(
        math.pi / 4
    )


def test_vehicle_state_immutable():

    state = VehicleState(
        pose=Pose2D(0.0, 0.0, 0.0),
        speed_mps=0.0,
        direction=MovementDirection.STATIONARY,
    )

    with pytest.raises(FrozenInstanceError):
        state.speed_mps = 1.0
