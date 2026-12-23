"""Persistent geometric ROS Path adapter contracts."""

import math

import pytest

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from avp_planning_core.models.enums import (
    MovementDirection,
)

from avp_planning_core.models.geometry import Pose2D

from avp_planning_core.models.path import (
    PathPoint,
    PlanningPath,
)

from avp_planning.adapters.geometry_adapter import (
    pose_to_pose2d,
)

from avp_planning.adapters.path_adapter import (
    planning_path_to_ros_path,
)


def make_path(direction):

    sign = direction.value

    return PlanningPath(
        points=(
            PathPoint(
                pose=Pose2D(0.0, 0.0, 0.0),
                direction=direction,
                curvature=0.0,
                accumulated_distance_m=0.0,
            ),
            PathPoint(
                pose=Pose2D(float(sign), 0.0, 0.0),
                direction=direction,
                curvature=0.0,
                accumulated_distance_m=1.0,
            ),
            PathPoint(
                pose=Pose2D(float(2 * sign), 0.0, 0.0),
                direction=MovementDirection.STATIONARY,
                curvature=0.0,
                accumulated_distance_m=2.0,
            ),
        )
    )


@pytest.mark.parametrize(
    "direction",
    (
        MovementDirection.FORWARD,
        MovementDirection.REVERSE,
    ),
)
def test_preserve_point_order_and_heading(direction):

    core = make_path(direction)

    result = planning_path_to_ros_path(
        core,
        "map",
        Time(sec=12, nanosec=345),
    )

    assert type(result) is Path
    assert len(result.poses) == len(core.points)

    for original, converted in zip(
        core.points,
        result.poses,
    ):

        assert type(converted) is PoseStamped

        recovered = pose_to_pose2d(
            converted.pose
        )

        assert recovered.x == original.pose.x
        assert recovered.y == original.pose.y
        assert recovered.yaw == original.pose.yaw
        assert converted.pose.position.z == 0.0


@pytest.mark.parametrize(
    "yaw",
    (
        0.0,
        math.pi / 2.0,
        -math.pi / 2.0,
        math.pi,
        -math.pi,
        0.37,
    ),
)
def test_preserve_vehicle_orientation(yaw):

    original = Pose2D(4.5, -3.2, yaw)

    core = PlanningPath(
        points=(
            PathPoint(
                pose=original,
                direction=MovementDirection.STATIONARY,
                curvature=0.0,
                accumulated_distance_m=0.0,
            ),
        )
    )

    result = planning_path_to_ros_path(
        core, "map", Time()
    )

    recovered = pose_to_pose2d(
        result.poses[0].pose
    )

    assert recovered.x == original.x
    assert recovered.y == original.y

    assert abs(
        math.remainder(
            recovered.yaw - original.yaw,
            math.tau,
        )
    ) <= 1e-12


def test_reverse_cusp_order_is_preserved():

    core = PlanningPath(
        points=(
            PathPoint(
                Pose2D(0.0, 0.0, 0.0),
                MovementDirection.FORWARD,
                0.0,
                0.0,
            ),
            PathPoint(
                Pose2D(1.0, 0.0, 0.0),
                MovementDirection.REVERSE,
                0.0,
                1.0,
            ),
            PathPoint(
                Pose2D(0.0, 0.0, 0.0),
                MovementDirection.STATIONARY,
                0.0,
                2.0,
            ),
        )
    )

    result = planning_path_to_ros_path(
        core, "map", Time()
    )

    assert [
        point.pose.position.x
        for point in result.poses
    ] == [0.0, 1.0, 0.0]

    assert all(
        pose_to_pose2d(point.pose).yaw == 0.0
        for point in result.poses
    )


@pytest.mark.parametrize(
    "frame_id",
    ("map", "parking_map"),
)
def test_frame_and_stamp_preserved(frame_id):

    core = make_path(
        MovementDirection.FORWARD
    )

    stamp = Time(sec=12, nanosec=345)

    result = planning_path_to_ros_path(
        core, frame_id, stamp
    )

    headers = [
        result.header,
        *[
            point.header
            for point in result.poses
        ],
    ]

    for header in headers:

        assert header.frame_id == frame_id
        assert header.stamp.sec == 12
        assert header.stamp.nanosec == 345


def test_stamp_copies_are_independent():

    core = make_path(
        MovementDirection.FORWARD
    )

    stamp = Time(sec=12, nanosec=345)

    result = planning_path_to_ros_path(
        core, "map", stamp
    )

    stamp.sec = 99

    assert result.header.stamp.sec == 12

    assert all(
        point.header.stamp.sec == 12
        for point in result.poses
    )

    result.poses[0].header.stamp.sec = 88

    assert result.header.stamp.sec == 12
    assert result.poses[1].header.stamp.sec == 12


def test_core_path_is_not_modified():

    core = make_path(
        MovementDirection.REVERSE
    )

    original_points = core.points

    result = planning_path_to_ros_path(
        core, "map", Time()
    )

    result.poses[0].pose.position.x = 999.0

    assert core.points is original_points
    assert core.points[0].pose.x == 0.0

    assert (
        core.points[0].direction
        is MovementDirection.REVERSE
    )

    assert core.length_m == 2.0


def test_empty_path_conversion():

    result = planning_path_to_ros_path(
        PlanningPath(points=()),
        "map",
        Time(sec=10),
    )

    assert type(result) is Path
    assert result.header.frame_id == "map"
    assert result.header.stamp.sec == 10
    assert len(result.poses) == 0


@pytest.mark.parametrize(
    "value",
    (None, (), [], Path()),
)
def test_invalid_path_type(value):

    with pytest.raises(TypeError):

        planning_path_to_ros_path(
            value, "map", Time()
        )


@pytest.mark.parametrize(
    "frame_id",
    ("", " ", "\t\n"),
)
def test_blank_frame_rejected(frame_id):

    with pytest.raises(ValueError):

        planning_path_to_ros_path(
            PlanningPath(points=()),
            frame_id,
            Time(),
        )


@pytest.mark.parametrize(
    "frame_id",
    (None, 1, True),
)
def test_invalid_frame_type(frame_id):

    with pytest.raises(TypeError):

        planning_path_to_ros_path(
            PlanningPath(points=()),
            frame_id,
            Time(),
        )


@pytest.mark.parametrize(
    "stamp",
    (None, 0, "now"),
)
def test_invalid_stamp_type(stamp):

    with pytest.raises(TypeError):

        planning_path_to_ros_path(
            PlanningPath(points=()),
            "map",
            stamp,
        )


@pytest.mark.parametrize(
    "nanosec",
    (1_000_000_000, 2**32 - 1),
)
def test_invalid_nanosec_rejected(nanosec):

    with pytest.raises(ValueError):

        planning_path_to_ros_path(
            PlanningPath(points=()),
            "map",
            Time(sec=0, nanosec=nanosec),
        )


@pytest.mark.parametrize(
    "sec,nanosec",
    (
        (0, 0),
        (-1, 500_000_000),
        (2**31 - 1, 999_999_999),
        (-(2**31), 0),
    ),
)
def test_valid_time_boundaries(sec, nanosec):

    result = planning_path_to_ros_path(
        PlanningPath(points=()),
        "map",
        Time(sec=sec, nanosec=nanosec),
    )

    assert result.header.stamp.sec == sec
    assert result.header.stamp.nanosec == nanosec
