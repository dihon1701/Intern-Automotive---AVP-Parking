"""Persistent contracts for foundational planning interfaces."""

import inspect

from dataclasses import FrozenInstanceError
from typing import get_type_hints

import pytest

from avp_planning_core.models.geometry import Pose2D
from avp_planning_core.models.path import PlanningPath

from avp_planning_core.planning.budget import PlanningBudget

from avp_planning_core.kinematics.vehicle_kinematics import (
    VehicleKinematics,
)

from avp_planning_core.collision.collision_checker import (
    CollisionChecker,
    CollisionResult,
)


@pytest.mark.parametrize(
    "protocol",
    [
        PlanningBudget,
        VehicleKinematics,
        CollisionChecker,
    ],
)
def test_interface_cannot_be_instantiated(protocol):
    with pytest.raises(TypeError):
        protocol()


@pytest.mark.parametrize(
    "interface,method_name,parameters,return_type",
    [
        (
            PlanningBudget,
            "remaining_time_sec",
            ("self",),
            float,
        ),
        (
            PlanningBudget,
            "remaining_iterations",
            ("self",),
            int,
        ),
        (
            PlanningBudget,
            "consume_iteration",
            ("self",),
            bool,
        ),
        (
            PlanningBudget,
            "is_cancelled",
            ("self",),
            bool,
        ),
        (
            PlanningBudget,
            "is_exhausted",
            ("self",),
            bool,
        ),
        (
            VehicleKinematics,
            "propagate",
            (
                "self",
                "pose",
                "signed_distance_m",
                "steering_angle_rad",
            ),
            Pose2D,
        ),
        (
            VehicleKinematics,
            "sample_motion",
            (
                "self",
                "pose",
                "signed_distance_m",
                "steering_angle_rad",
                "sampling_step_m",
            ),
            tuple[Pose2D, ...],
        ),
        (
            CollisionChecker,
            "check_pose",
            ("self", "pose"),
            CollisionResult,
        ),
        (
            CollisionChecker,
            "check_motion",
            (
                "self",
                "start_pose",
                "signed_distance_m",
                "steering_angle_rad",
            ),
            CollisionResult,
        ),
        (
            CollisionChecker,
            "check_path",
            ("self", "path"),
            CollisionResult,
        ),
    ],
)
def test_interface_signature(
    interface,
    method_name,
    parameters,
    return_type,
):
    method = getattr(interface, method_name)

    signature = inspect.signature(method)

    assert tuple(signature.parameters) == parameters

    hints = get_type_hints(method)

    assert hints["return"] == return_type


def test_existing_model_type_bindings():
    propagation_hints = get_type_hints(
        VehicleKinematics.propagate
    )

    collision_hints = get_type_hints(
        CollisionChecker.check_path
    )

    assert propagation_hints["pose"] is Pose2D

    assert collision_hints["path"] is PlanningPath


def test_valid_collision_result():
    result = CollisionResult(is_valid=True)

    assert result.is_valid is True
    assert result.obstacle_ids == ()
    assert result.outside_drivable_region is False
    assert result.first_invalid_pose is None


def test_collision_result_with_obstacle():
    pose = Pose2D(1.0, 2.0, 0.0)

    result = CollisionResult(
        is_valid=False,
        obstacle_ids=("parked_vehicle_01",),
        first_invalid_pose=pose,
    )

    assert result.is_valid is False
    assert result.obstacle_ids == ("parked_vehicle_01",)
    assert result.first_invalid_pose is pose


def test_outside_drivable_region():
    result = CollisionResult(
        is_valid=False,
        outside_drivable_region=True,
    )

    assert result.outside_drivable_region is True


def test_uncertified_motion_can_be_invalid():
    result = CollisionResult(is_valid=False)

    assert result.is_valid is False
    assert result.obstacle_ids == ()
    assert result.outside_drivable_region is False


def test_collision_result_is_immutable():
    result = CollisionResult(is_valid=True)

    with pytest.raises(FrozenInstanceError):
        result.is_valid = False


@pytest.mark.parametrize(
    "kwargs,error_type",
    [
        (
            {"is_valid": 1},
            TypeError,
        ),
        (
            {
                "is_valid": False,
                "obstacle_ids": ["obstacle_01"],
            },
            TypeError,
        ),
        (
            {
                "is_valid": False,
                "obstacle_ids": (1,),
            },
            TypeError,
        ),
        (
            {
                "is_valid": False,
                "obstacle_ids": (" ",),
            },
            ValueError,
        ),
        (
            {
                "is_valid": False,
                "obstacle_ids": ("obs", "obs"),
            },
            ValueError,
        ),
        (
            {
                "is_valid": False,
                "outside_drivable_region": 1,
            },
            TypeError,
        ),
        (
            {
                "is_valid": False,
                "first_invalid_pose": (0.0, 0.0, 0.0),
            },
            TypeError,
        ),
        (
            {
                "is_valid": True,
                "obstacle_ids": ("obstacle_01",),
            },
            ValueError,
        ),
        (
            {
                "is_valid": True,
                "outside_drivable_region": True,
            },
            ValueError,
        ),
        (
            {
                "is_valid": True,
                "first_invalid_pose": Pose2D(0.0, 0.0, 0.0),
            },
            ValueError,
        ),
    ],
)
def test_invalid_collision_result(kwargs, error_type):
    with pytest.raises(error_type):
        CollisionResult(**kwargs)
