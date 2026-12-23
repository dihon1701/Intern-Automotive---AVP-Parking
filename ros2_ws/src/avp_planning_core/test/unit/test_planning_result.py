"""Focused tests for result context and path segments."""

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.enums import (
    PathSegmentType,
)

from avp_planning_core.models.geometry import Pose2D

from avp_planning_core.models.planning_result import (
    PlanningResultContext,
    PathSegmentInfo,
)


@pytest.fixture
def context():

    return PlanningResultContext(
        request_id="parking_001",
        map_sha256="a" * 64,
        scenario_sha256="b" * 64,
        config_sha256="c" * 64,
        frame_id="map",
        start_pose=Pose2D(0.0, -3.0, 0.0),
        goal_pose=Pose2D(
            4.5,
            1.655,
            1.5707963267948966,
        ),
    )


@pytest.fixture
def road_segment():

    return PathSegmentInfo(
        segment_type=PathSegmentType.ROAD,
        start_point_index=0,
        end_point_index=2,
    )


def test_result_context(context):

    assert context.request_id == "parking_001"
    assert context.map_sha256 == "a" * 64
    assert context.scenario_sha256 == "b" * 64
    assert context.config_sha256 == "c" * 64
    assert context.frame_id == "map"

    assert context.start_pose == Pose2D(
        0.0, -3.0, 0.0
    )

    assert context.goal_pose.x == 4.5
    assert context.goal_pose.y == 1.655


@pytest.mark.parametrize(
    "field",
    [
        "map_sha256",
        "scenario_sha256",
        "config_sha256",
    ],
)
def test_result_context_fingerprint_change(
    context, field
):

    updated = replace(
        context,
        **{field: "d" * 64},
    )

    assert updated != context


@pytest.mark.parametrize(
    "field,value",
    [
        ("request_id", ""),
        ("frame_id", "   "),
        ("map_sha256", "a" * 63),
        ("scenario_sha256", "b" * 65),
        ("config_sha256", "C" * 64),
        ("config_sha256", "z" * 64),
    ],
)
def test_invalid_context_values(
    context, field, value
):

    with pytest.raises(ValueError):

        replace(
            context,
            **{field: value},
        )


@pytest.mark.parametrize(
    "field,value",
    [
        ("request_id", 1),
        ("frame_id", None),
        ("map_sha256", None),
        ("scenario_sha256", 123),
        ("config_sha256", b"a" * 64),
        ("start_pose", (0.0, 0.0, 0.0)),
        ("goal_pose", None),
    ],
)
def test_invalid_context_types(
    context, field, value
):

    with pytest.raises(TypeError):

        replace(
            context,
            **{field: value},
        )


def test_context_immutable(context):

    with pytest.raises(FrozenInstanceError):

        context.request_id = "parking_002"


def test_road_segment(road_segment):

    assert (
        road_segment.segment_type
        is PathSegmentType.ROAD
    )

    assert road_segment.start_point_index == 0
    assert road_segment.end_point_index == 2


def test_parking_segment():

    segment = PathSegmentInfo(
        segment_type=PathSegmentType.PARKING,
        start_point_index=2,
        end_point_index=6,
    )

    assert (
        segment.segment_type
        is PathSegmentType.PARKING
    )

    assert segment.start_point_index == 2
    assert segment.end_point_index == 6


def test_shared_transition_point(road_segment):

    parking = PathSegmentInfo(
        segment_type=PathSegmentType.PARKING,
        start_point_index=2,
        end_point_index=6,
    )

    assert (
        road_segment.end_point_index
        == parking.start_point_index
    )

    road_intervals = set(
        range(
            road_segment.start_point_index,
            road_segment.end_point_index,
        )
    )

    parking_intervals = set(
        range(
            parking.start_point_index,
            parking.end_point_index,
        )
    )

    assert road_intervals.isdisjoint(
        parking_intervals
    )

    assert (
        road_intervals | parking_intervals
        == set(range(6))
    )


def test_zero_motion_segment():

    segment = PathSegmentInfo(
        segment_type=PathSegmentType.ROAD,
        start_point_index=0,
        end_point_index=0,
    )

    assert (
        segment.start_point_index
        == segment.end_point_index
    )


@pytest.mark.parametrize(
    "field,value",
    [
        ("start_point_index", -1),
        ("end_point_index", -1),
        ("start_point_index", 3),
    ],
)
def test_invalid_segment_values(
    road_segment, field, value
):

    with pytest.raises(ValueError):

        replace(
            road_segment,
            **{field: value},
        )


@pytest.mark.parametrize(
    "field,value",
    [
        ("segment_type", 1),
        ("start_point_index", True),
        ("end_point_index", 2.5),
        ("end_point_index", None),
    ],
)
def test_invalid_segment_types(
    road_segment, field, value
):

    with pytest.raises(TypeError):

        replace(
            road_segment,
            **{field: value},
        )


def test_segment_immutable(road_segment):

    with pytest.raises(FrozenInstanceError):

        road_segment.end_point_index = 3
