"""Focused unit tests for motion path models."""

import math

from dataclasses import FrozenInstanceError

import pytest

from avp_planning_core.models.enums import MovementDirection
from avp_planning_core.models.geometry import Pose2D

from avp_planning_core.models.path import (
    PathPoint,
    PlanningPath,
)


F = MovementDirection.FORWARD
R = MovementDirection.REVERSE
S = MovementDirection.STATIONARY


def point(x, distance, direction=F, curvature=0.0):

    return PathPoint(
        pose=Pose2D(x, 0.0, 0.0),
        direction=direction,
        curvature=curvature,
        accumulated_distance_m=distance,
    )


def test_path_point_fields():

    pose = Pose2D(1.0, 2.0, 0.3)

    result = PathPoint(
        pose=pose,
        direction=F,
        curvature=0.2,
        accumulated_distance_m=1.5,
    )

    assert result.pose == pose
    assert result.direction is F
    assert result.curvature == pytest.approx(0.2)
    assert result.accumulated_distance_m == 1.5


def test_reverse_preserves_steering_curvature():

    result = point(
        0.0, 0.0,
        direction=R,
        curvature=0.2,
    )

    assert result.curvature == pytest.approx(0.2)
    assert result.direction is R


def test_empty_path():

    path = PlanningPath(points=())

    assert path.points == ()
    assert path.length_m == 0.0


def test_single_stationary_point():

    path = PlanningPath(
        points=(point(0.0, 0.0, S),)
    )

    assert path.length_m == 0.0


def test_forward_path():

    path = PlanningPath(
        points=(
            point(0.0, 0.0, F),
            point(1.0, 1.0, F),
            point(2.0, 2.0, S),
        )
    )

    assert len(path.points) == 3
    assert path.length_m == 2.0


def test_reverse_path():

    path = PlanningPath(
        points=(
            point(0.0, 0.0, R),
            point(-1.0, 1.0, R),
            point(-2.0, 2.0, S),
        )
    )

    assert path.length_m == 2.0


def test_shared_direction_change_point():

    path = PlanningPath(
        points=(
            point(0.0, 0.0, F),
            point(1.0, 1.0, R),
            point(0.0, 2.0, S),
        )
    )

    assert path.points[1].direction is R
    assert path.length_m == 2.0


def test_arc_length_is_not_chord_length():

    radius = 4.0
    angle = math.pi / 2.0
    arc_length = radius * angle

    path = PlanningPath(
        points=(
            PathPoint(
                Pose2D(0.0, 0.0, 0.0),
                F,
                1.0 / radius,
                0.0,
            ),
            PathPoint(
                Pose2D(radius, radius, angle),
                S,
                0.0,
                arc_length,
            ),
        )
    )

    chord = math.hypot(radius, radius)

    assert path.length_m == pytest.approx(arc_length)
    assert path.length_m > chord


@pytest.mark.parametrize(
    "curvature",
    [math.nan, math.inf, -math.inf],
)
def test_invalid_curvature(curvature):

    with pytest.raises(ValueError):
        point(0.0, 0.0, F, curvature)


@pytest.mark.parametrize(
    "distance",
    [-1.0, math.nan, math.inf, -math.inf],
)
def test_invalid_accumulated_distance(distance):

    with pytest.raises(ValueError):
        point(0.0, distance)


def test_stationary_nonzero_curvature():

    with pytest.raises(ValueError):
        point(0.0, 0.0, S, 0.1)


@pytest.mark.parametrize(
    "field,value",
    [
        ("pose", (0.0, 0.0, 0.0)),
        ("direction", 1),
        ("curvature", True),
        ("accumulated_distance_m", "1.0"),
    ],
)
def test_invalid_point_types(field, value):

    arguments = {
        "pose": Pose2D(0.0, 0.0, 0.0),
        "direction": F,
        "curvature": 0.0,
        "accumulated_distance_m": 0.0,
    }

    arguments[field] = value

    with pytest.raises(TypeError):
        PathPoint(**arguments)


def test_path_requires_tuple():

    with pytest.raises(TypeError):
        PlanningPath(points=[])


def test_path_requires_path_points():

    with pytest.raises(TypeError):
        PlanningPath(
            points=(Pose2D(0.0, 0.0, 0.0),)
        )


@pytest.mark.parametrize(
    "points",
    [
        # Nonzero initial distance.
        (
            point(0.0, 1.0, F),
            point(1.0, 2.0, S),
        ),

        # Equal accumulated distances.
        (
            point(0.0, 0.0, F),
            point(1.0, 0.0, S),
        ),

        # Decreasing accumulated distance.
        (
            point(0.0, 0.0, F),
            point(2.0, 2.0, F),
            point(1.0, 1.0, S),
        ),

        # Interior stationary point.
        (
            point(0.0, 0.0, F),
            point(1.0, 1.0, S),
            point(2.0, 2.0, S),
        ),

        # Moving terminal point.
        (
            point(0.0, 0.0, F),
            point(1.0, 1.0, F),
        ),

        # Single moving point.
        (
            point(0.0, 0.0, F),
        ),
    ],
)
def test_invalid_path_structure(points):

    with pytest.raises(ValueError):
        PlanningPath(points=points)


def test_path_point_immutable():

    result = point(0.0, 0.0)

    with pytest.raises(FrozenInstanceError):
        result.curvature = 0.1


def test_planning_path_immutable():

    path = PlanningPath(points=())

    with pytest.raises(FrozenInstanceError):
        path.points = (point(0.0, 0.0, S),)
