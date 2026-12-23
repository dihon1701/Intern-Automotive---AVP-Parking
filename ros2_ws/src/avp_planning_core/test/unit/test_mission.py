"""Focused unit tests for mission data models."""

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.enums import (
    MissionType,
    ParkingMode,
)

from avp_planning_core.models.geometry import Pose2D

from avp_planning_core.models.mission import (
    MissionRequest,
    ResolvedMission,
)




@pytest.fixture
def parking():

    return MissionRequest(
        request_id="parking_001",
        mission_type=MissionType.PARKING,
        target_parking_id="P02",
        parking_mode=ParkingMode.FORWARD,
    )


@pytest.fixture
def unparking():

    return MissionRequest(
        request_id="unparking_001",
        mission_type=MissionType.UNPARKING,
        source_parking_id="P02",
        target_pose=Pose2D(-4.0, -3.0, 0.0),
    )


@pytest.fixture
def resolved(parking):

    return ResolvedMission(
        mission=parking,
        goal_pose=Pose2D(4.5, 1.655, 1.5707963267948966),
        approach_lanelet_ids=(102,),
        allowed_parking_ids=("P02",),
    )












def test_forward_parking(parking):

    assert parking.mission_type is MissionType.PARKING
    assert parking.parking_mode is ParkingMode.FORWARD
    assert parking.target_parking_id == "P02"
    assert parking.source_parking_id is None
    assert parking.target_pose is None


def test_reverse_parking(parking):

    updated = replace(
        parking,
        parking_mode=ParkingMode.REVERSE,
    )

    assert updated.parking_mode is ParkingMode.REVERSE


def test_unparking(unparking):

    assert unparking.mission_type is MissionType.UNPARKING
    assert unparking.source_parking_id == "P02"
    assert unparking.target_parking_id is None
    assert unparking.parking_mode is None
    assert unparking.target_pose == Pose2D(-4.0, -3.0, 0.0)


@pytest.mark.parametrize(
    "field,value",
    [
        ("request_id", ""),
        ("target_parking_id", None),
        ("target_parking_id", ""),
        ("parking_mode", None),
        ("source_parking_id", "P01"),
        ("target_pose", Pose2D(0.0, 0.0, 0.0)),
    ],
)
def test_invalid_parking_request(
    parking, field, value
):

    with pytest.raises(ValueError):
        replace(parking, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("source_parking_id", None),
        ("source_parking_id", ""),
        ("target_pose", None),
        ("target_parking_id", "P01"),
        ("parking_mode", ParkingMode.FORWARD),
    ],
)
def test_invalid_unparking_request(
    unparking, field, value
):

    with pytest.raises(ValueError):
        replace(unparking, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("request_id", 1),
        ("mission_type", 1),
        ("target_parking_id", 2),
        ("source_parking_id", 2),
        ("parking_mode", 1),
        ("target_pose", (0.0, 0.0, 0.0)),
    ],
)
def test_invalid_mission_types(
    parking, field, value
):

    with pytest.raises(TypeError):
        replace(parking, **{field: value})


def test_resolved_parking(resolved, parking):

    assert resolved.mission is parking
    assert resolved.allowed_parking_ids == ("P02",)
    assert resolved.approach_lanelet_ids == (102,)

    assert resolved.goal_pose.x == 4.5
    assert resolved.goal_pose.y == 1.655


def test_resolved_unparking(unparking):

    result = ResolvedMission(
        mission=unparking,
        goal_pose=unparking.target_pose,
        approach_lanelet_ids=(102,),
        allowed_parking_ids=("P02",),
    )

    assert result.goal_pose == unparking.target_pose


def test_unparking_goal_must_match(unparking):

    with pytest.raises(ValueError):

        ResolvedMission(
            mission=unparking,
            goal_pose=Pose2D(0.0, 0.0, 0.0),
            approach_lanelet_ids=(102,),
            allowed_parking_ids=("P02",),
        )


def test_unparking_source_must_be_authorized(unparking):

    with pytest.raises(ValueError):

        ResolvedMission(
            mission=unparking,
            goal_pose=unparking.target_pose,
            approach_lanelet_ids=(102,),
            allowed_parking_ids=("P01",),
        )


@pytest.mark.parametrize(
    "field,value",
    [
        ("allowed_parking_ids", ()),
        ("allowed_parking_ids", ("P01",)),
        ("allowed_parking_ids", ("P02", "P02")),
        ("allowed_parking_ids", ("P02", "")),
        ("approach_lanelet_ids", (0,)),
        ("approach_lanelet_ids", (102, 102)),
    ],
)
def test_invalid_resolved_values(
    resolved, field, value
):

    with pytest.raises(ValueError):
        replace(resolved, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("mission", None),
        ("goal_pose", (0.0, 0.0, 0.0)),
        ("approach_lanelet_ids", [102]),
        ("approach_lanelet_ids", (True,)),
        ("allowed_parking_ids", ["P02"]),
        ("allowed_parking_ids", (2,)),
    ],
)
def test_invalid_resolved_types(
    resolved, field, value
):

    with pytest.raises(TypeError):
        replace(resolved, **{field: value})




def test_mission_immutable(parking):

    with pytest.raises(FrozenInstanceError):
        parking.target_parking_id = "P03"


def test_resolved_mission_immutable(resolved):

    with pytest.raises(FrozenInstanceError):
        resolved.allowed_parking_ids = ("P03",)
