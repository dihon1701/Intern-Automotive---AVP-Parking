"""Focused tests for static obstacle models."""

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.enums import ObstacleType
from avp_planning_core.models.geometry import (
    Point2D,
    Polygon2D,
)

from avp_planning_core.models.obstacles import (
    StaticObstacle,
)


@pytest.fixture
def boundary():

    return Polygon2D(
        exterior=(
            Point2D(0.0, 0.0),
            Point2D(4.89, 0.0),
            Point2D(4.89, 1.896),
            Point2D(0.0, 1.896),
        )
    )


@pytest.fixture
def obstacle(boundary):

    return StaticObstacle(
        obstacle_id="vehicle_01",
        boundary=boundary,
        obstacle_type=ObstacleType.PARKED_VEHICLE,
        parking_id="P01",
    )


def test_parked_vehicle(obstacle, boundary):

    assert obstacle.obstacle_id == "vehicle_01"
    assert obstacle.boundary == boundary

    assert (
        obstacle.obstacle_type
        is ObstacleType.PARKED_VEHICLE
    )

    assert obstacle.parking_id == "P01"


def test_fixed_obstacle(boundary):

    obstacle = StaticObstacle(
        obstacle_id="pillar_01",
        boundary=boundary,
        obstacle_type=ObstacleType.FIXED_OBSTACLE,
    )

    assert obstacle.parking_id is None

    assert (
        obstacle.obstacle_type
        is ObstacleType.FIXED_OBSTACLE
    )


def test_obstacle_preserves_physical_boundary(
    obstacle, boundary
):

    assert obstacle.boundary is boundary


@pytest.mark.parametrize(
    "field,value",
    [
        ("obstacle_id", ""),
        ("obstacle_id", "   "),
        ("parking_id", ""),
        ("parking_id", "   "),
    ],
)
def test_empty_obstacle_identifiers(
    obstacle, field, value
):

    with pytest.raises(ValueError):
        replace(obstacle, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("obstacle_id", 1),
        ("boundary", ()),
        ("obstacle_type", 1),
        ("parking_id", 101),
    ],
)
def test_invalid_obstacle_types(
    obstacle, field, value
):

    with pytest.raises(TypeError):
        replace(obstacle, **{field: value})


def test_obstacle_immutable(obstacle):

    with pytest.raises(FrozenInstanceError):
        obstacle.parking_id = "P02"
