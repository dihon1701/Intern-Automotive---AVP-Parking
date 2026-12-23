"""Focused tests for TransitionCandidate."""

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.geometry import Pose2D
from avp_planning_core.models.transition import (
    TransitionCandidate,
)


@pytest.fixture
def candidate():

    return TransitionCandidate(
        candidate_id="candidate_001",
        pose=Pose2D(2.0, -3.0, 0.0),
        lanelet_id=102,
        route_distance_m=12.5,
        priority_score=0.8,
    )


def test_transition_candidate(candidate):

    assert candidate.candidate_id == "candidate_001"
    assert candidate.pose == Pose2D(2.0, -3.0, 0.0)
    assert candidate.lanelet_id == 102
    assert candidate.route_distance_m == 12.5
    assert candidate.priority_score == 0.8


def test_lower_score_has_higher_priority(candidate):

    preferred = replace(
        candidate,
        candidate_id="candidate_002",
        priority_score=-0.5,
    )

    ordered = sorted(
        (candidate, preferred),
        key=lambda item: item.priority_score,
    )

    assert ordered[0] == preferred


def test_negative_lanelet_id(candidate):

    assert replace(
        candidate,
        lanelet_id=-102,
    ).lanelet_id == -102


def test_zero_route_distance(candidate):

    assert replace(
        candidate,
        route_distance_m=0,
    ).route_distance_m == 0.0


@pytest.mark.parametrize(
    "field,value",
    [
        ("candidate_id", ""),
        ("candidate_id", "   "),
        ("lanelet_id", 0),
        ("route_distance_m", -0.1),
        ("route_distance_m", float("inf")),
        ("route_distance_m", float("nan")),
        ("priority_score", float("inf")),
        ("priority_score", float("-inf")),
        ("priority_score", float("nan")),
    ],
)
def test_invalid_values(candidate, field, value):

    with pytest.raises(ValueError):
        replace(candidate, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("candidate_id", None),
        ("pose", (2.0, -3.0, 0.0)),
        ("lanelet_id", True),
        ("lanelet_id", 102.0),
        ("route_distance_m", True),
        ("route_distance_m", "12.5"),
        ("priority_score", False),
        ("priority_score", None),
    ],
)
def test_invalid_types(candidate, field, value):

    with pytest.raises(TypeError):
        replace(candidate, **{field: value})


def test_numeric_normalization(candidate):

    result = replace(
        candidate,
        route_distance_m=10,
        priority_score=-1,
    )

    assert type(result.route_distance_m) is float
    assert type(result.priority_score) is float


def test_candidate_immutable(candidate):

    with pytest.raises(FrozenInstanceError):
        candidate.priority_score = 0.0
