"""Focused unit tests for route data models."""

import math

from dataclasses import FrozenInstanceError

import pytest

from avp_planning_core.models.geometry import Pose2D

from avp_planning_core.models.route import (
    GlobalRoute,
    ReferencePath,
)


def test_global_route():

    route = GlobalRoute(
        lanelet_ids=(101, 102, 103),
        route_length_m=25.0,
    )

    assert route.lanelet_ids == (101, 102, 103)
    assert route.route_length_m == 25.0


def test_route_preserves_traversal_order():

    route = GlobalRoute(
        lanelet_ids=(103, 101, 103),
        route_length_m=30.0,
    )

    assert route.lanelet_ids == (103, 101, 103)


def test_negative_lanelet_id():

    route = GlobalRoute(
        lanelet_ids=(-101,),
        route_length_m=5.0,
    )

    assert route.lanelet_ids == (-101,)


def test_empty_route():

    route = GlobalRoute(
        lanelet_ids=(),
        route_length_m=0.0,
    )

    assert route.route_length_m == 0.0


def test_empty_route_nonzero_length():

    with pytest.raises(ValueError):
        GlobalRoute(
            lanelet_ids=(),
            route_length_m=1.0,
        )


@pytest.mark.parametrize(
    "lanelet_ids",
    [
        [101, 102],
        (True,),
        ("101",),
        (101.0,),
    ],
)
def test_invalid_lanelet_id_types(lanelet_ids):

    with pytest.raises(TypeError):
        GlobalRoute(
            lanelet_ids=lanelet_ids,
            route_length_m=10.0,
        )


def test_zero_lanelet_id():

    with pytest.raises(ValueError):
        GlobalRoute(
            lanelet_ids=(0,),
            route_length_m=10.0,
        )


@pytest.mark.parametrize(
    "length",
    [-1.0, math.nan, math.inf, -math.inf],
)
def test_invalid_route_length(length):

    with pytest.raises(ValueError):
        GlobalRoute(
            lanelet_ids=(101,),
            route_length_m=length,
        )


def test_invalid_route_length_type():

    with pytest.raises(TypeError):
        GlobalRoute(
            lanelet_ids=(101,),
            route_length_m=True,
        )


def test_reference_path():

    poses = (
        Pose2D(0.0, 0.0, 0.0),
        Pose2D(1.0, 0.0, 0.0),
        Pose2D(2.0, 0.0, 0.0),
    )

    reference = ReferencePath(
        poses=poses,
        lanelet_ids=(101, 102),
        length_m=2.0,
    )

    assert reference.poses == poses
    assert reference.lanelet_ids == (101, 102)
    assert reference.length_m == 2.0


def test_empty_reference_path():

    reference = ReferencePath(
        poses=(),
        lanelet_ids=(),
        length_m=0.0,
    )

    assert reference.length_m == 0.0


def test_single_reference_pose():

    reference = ReferencePath(
        poses=(Pose2D(0.0, 0.0, 0.0),),
        lanelet_ids=(101,),
        length_m=0.0,
    )

    assert len(reference.poses) == 1


@pytest.mark.parametrize(
    "poses",
    [
        (),
        (Pose2D(0.0, 0.0, 0.0),),
    ],
)
def test_short_reference_nonzero_length(poses):

    with pytest.raises(ValueError):
        ReferencePath(
            poses=poses,
            lanelet_ids=(101,),
            length_m=1.0,
        )


@pytest.mark.parametrize(
    "poses",
    [
        [],
        ((0.0, 0.0, 0.0),),
    ],
)
def test_invalid_reference_pose_types(poses):

    with pytest.raises(TypeError):
        ReferencePath(
            poses=poses,
            lanelet_ids=(101,),
            length_m=0.0,
        )


def test_invalid_reference_lanelet_ids():

    with pytest.raises(TypeError):
        ReferencePath(
            poses=(),
            lanelet_ids=[101],
            length_m=0.0,
        )


@pytest.mark.parametrize(
    "length",
    [-1.0, math.nan, math.inf],
)
def test_invalid_reference_length(length):

    with pytest.raises(ValueError):
        ReferencePath(
            poses=(
                Pose2D(0.0, 0.0, 0.0),
                Pose2D(1.0, 0.0, 0.0),
            ),
            lanelet_ids=(101,),
            length_m=length,
        )


def test_global_route_immutable():

    route = GlobalRoute(
        lanelet_ids=(101,),
        route_length_m=5.0,
    )

    with pytest.raises(FrozenInstanceError):
        route.route_length_m = 10.0


def test_reference_path_immutable():

    reference = ReferencePath(
        poses=(),
        lanelet_ids=(),
        length_m=0.0,
    )

    with pytest.raises(FrozenInstanceError):
        reference.length_m = 1.0
