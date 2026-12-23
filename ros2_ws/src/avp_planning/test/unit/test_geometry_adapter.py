"""Persistent ROS geometry adapter contracts."""

import math

import pytest

from geometry_msgs.msg import Pose, Quaternion

from avp_planning_core.models.geometry import Pose2D

from avp_planning.adapters.geometry_adapter import (
    yaw_to_quaternion,
    quaternion_to_yaw,
    pose_to_pose2d,
    pose2d_to_pose,
)


ANGLES = (
    0.0,
    math.pi / 2.0,
    -math.pi / 2.0,
    math.pi,
    -math.pi,
    2.0 * math.pi,
    -2.0 * math.pi,
    0.37,
    -2.4,
)


def angular_error(first, second):

    return abs(
        math.remainder(
            first - second,
            math.tau,
        )
    )


@pytest.mark.parametrize("yaw", ANGLES)
def test_yaw_to_unit_planar_quaternion(yaw):

    q = yaw_to_quaternion(yaw)

    assert type(q) is Quaternion
    assert q.x == 0.0
    assert q.y == 0.0

    assert math.hypot(
        q.x, q.y, q.z, q.w
    ) == pytest.approx(1.0, abs=1e-12)


@pytest.mark.parametrize("yaw", ANGLES)
def test_yaw_round_trip(yaw):

    q = yaw_to_quaternion(yaw)

    actual = quaternion_to_yaw(q)

    expected = Pose2D(
        0.0, 0.0, yaw
    ).yaw

    assert -math.pi <= actual < math.pi

    assert angular_error(
        actual, expected
    ) <= 1e-12


@pytest.mark.parametrize("yaw", ANGLES)
def test_quaternion_sign_equivalence(yaw):

    q = yaw_to_quaternion(yaw)

    negative = Quaternion(
        x=-q.x,
        y=-q.y,
        z=-q.z,
        w=-q.w,
    )

    assert angular_error(
        quaternion_to_yaw(q),
        quaternion_to_yaw(negative),
    ) <= 1e-12


@pytest.mark.parametrize(
    "scale",
    (1.0 - 5e-7, 1.0 + 5e-7),
)
def test_valid_quaternion_normalization(scale):

    q = yaw_to_quaternion(0.7)

    scaled = Quaternion(
        z=q.z * scale,
        w=q.w * scale,
    )

    before = (
        scaled.x,
        scaled.y,
        scaled.z,
        scaled.w,
    )

    assert angular_error(
        quaternion_to_yaw(scaled),
        0.7,
    ) <= 1e-12

    assert (
        scaled.x,
        scaled.y,
        scaled.z,
        scaled.w,
    ) == before


@pytest.mark.parametrize(
    "components",
    (
        (0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 1.01),
        (0.0, 0.0, 0.0, 0.99),
        (float("nan"), 0.0, 0.0, 1.0),
        (0.0, float("inf"), 0.0, 1.0),
        (0.0, 0.0, float("-inf"), 1.0),
        (0.0, 0.0, 0.0, float("nan")),
    ),
)
def test_invalid_quaternion_rejected(components):

    q = Quaternion(
        x=components[0],
        y=components[1],
        z=components[2],
        w=components[3],
    )

    with pytest.raises(ValueError):
        quaternion_to_yaw(q)


@pytest.mark.parametrize("axis", ("x", "y"))
def test_non_planar_orientation_rejected(axis):

    angle = 0.01

    q = Quaternion(
        w=math.cos(angle / 2.0)
    )

    setattr(
        q,
        axis,
        math.sin(angle / 2.0),
    )

    with pytest.raises(ValueError):
        quaternion_to_yaw(q)


@pytest.mark.parametrize("axis", ("x", "y"))
def test_planar_tilt_within_tolerance(axis):

    angle = 5e-7

    q = Quaternion(
        w=math.cos(angle / 2.0)
    )

    setattr(
        q,
        axis,
        math.sin(angle / 2.0),
    )

    assert quaternion_to_yaw(q) == pytest.approx(0.0)


@pytest.mark.parametrize(
    "yaw",
    (
        float("nan"),
        float("inf"),
        float("-inf"),
    ),
)
def test_nonfinite_yaw_rejected(yaw):

    with pytest.raises(ValueError):
        yaw_to_quaternion(yaw)


@pytest.mark.parametrize(
    "yaw",
    (True, "0.5", None),
)
def test_invalid_yaw_type_rejected(yaw):

    with pytest.raises(TypeError):
        yaw_to_quaternion(yaw)


@pytest.mark.parametrize("yaw", ANGLES)
def test_pose_round_trip(yaw):

    original = Pose2D(
        x=4.5,
        y=-3.2,
        yaw=yaw,
    )

    ros_pose = pose2d_to_pose(original)

    assert type(ros_pose) is Pose

    assert ros_pose.position.x == original.x
    assert ros_pose.position.y == original.y
    assert ros_pose.position.z == 0.0

    recovered = pose_to_pose2d(ros_pose)

    assert recovered.x == original.x
    assert recovered.y == original.y

    assert angular_error(
        recovered.yaw,
        original.yaw,
    ) <= 1e-12


@pytest.mark.parametrize(
    "field",
    ("x", "y", "z"),
)
@pytest.mark.parametrize(
    "value",
    (
        float("nan"),
        float("inf"),
        float("-inf"),
    ),
)
def test_nonfinite_position_rejected(field, value):

    pose = Pose()

    pose.orientation.w = 1.0

    setattr(
        pose.position,
        field,
        value,
    )

    with pytest.raises(ValueError):
        pose_to_pose2d(pose)


def test_finite_z_is_discarded_without_mutation():

    pose = Pose()

    pose.position.x = 2.0
    pose.position.y = -1.0
    pose.position.z = 0.5

    pose.orientation.w = 1.0

    result = pose_to_pose2d(pose)

    assert result == Pose2D(
        2.0, -1.0, 0.0
    )

    assert pose.position.z == 0.5


@pytest.mark.parametrize(
    "converter,value",
    (
        (quaternion_to_yaw, None),
        (quaternion_to_yaw, Pose()),
        (pose_to_pose2d, None),
        (pose_to_pose2d, Quaternion()),
        (pose2d_to_pose, None),
        (pose2d_to_pose, Pose()),
    ),
)
def test_invalid_message_type_rejected(converter, value):

    with pytest.raises(TypeError):
        converter(value)
