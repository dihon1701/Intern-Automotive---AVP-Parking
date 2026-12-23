"""Persistent tests for parking rectangle geometry."""

import math

import pytest

from avp_planning_core.models.geometry import (
    Point2D,
    Polygon2D,
)

from avp_planning_core.map.parking_geometry import (
    compute_parking_center,
    compute_parking_inward_yaw,
)


def rectangle(angle=0.0):
    c = math.cos(angle)
    s = math.sin(angle)

    return tuple(
        Point2D(
            10.0 + x * c - y * s,
            20.0 + x * s + y * c,
        )
        for x, y in (
            (-1.5, -3.0),
            (1.5, -3.0),
            (1.5, 3.0),
            (-1.5, 3.0),
        )
    )


@pytest.mark.parametrize(
    "angle",
    [0.0, math.pi / 6, math.pi / 2, -math.pi / 3, math.pi],
)
@pytest.mark.parametrize("reverse_winding", [False, True])
@pytest.mark.parametrize("reverse_entrance", [False, True])
def test_rotated_rectangle(
    angle,
    reverse_winding,
    reverse_entrance,
):
    vertices = rectangle(angle)

    entrance = vertices[:2]

    if reverse_winding:
        vertices = vertices[::-1]

    if reverse_entrance:
        entrance = entrance[::-1]

    boundary = Polygon2D(vertices)

    center = compute_parking_center(boundary)

    assert center.x == pytest.approx(10.0, abs=1e-9)
    assert center.y == pytest.approx(20.0, abs=1e-9)

    yaw = compute_parking_inward_yaw(
        boundary,
        entrance,
    )

    expected = angle + math.pi / 2

    error = math.remainder(
        yaw - expected,
        math.tau,
    )

    assert abs(error) <= 1e-9


def test_closed_rectangle_ring():
    vertices = rectangle()

    boundary = Polygon2D(
        vertices + (vertices[0],)
    )

    center = compute_parking_center(boundary)

    assert center.x == pytest.approx(10.0)
    assert center.y == pytest.approx(20.0)


@pytest.mark.parametrize(
    "coordinates",
    [
        [(0, 0), (3, 0), (0, 6)],
        [(0, 0), (3, 0), (4, 6), (0, 6)],
        [(0, 0), (3, 6), (3, 0), (0, 6)],
        [(0, 0), (1, 0), (2, 0), (3, 0)],
    ],
    ids=[
        "triangle",
        "non_rectangle",
        "self_intersection",
        "degenerate",
    ],
)
def test_invalid_rectangle(coordinates):
    boundary = Polygon2D(
        tuple(
            Point2D(x, y)
            for x, y in coordinates
        )
    )

    with pytest.raises(ValueError):
        compute_parking_center(boundary)


@pytest.mark.parametrize(
    "entrance",
    [
        (Point2D(8.5, 17), Point2D(10, 17)),
        (Point2D(8.5, 17), Point2D(11.5, 23)),
        (Point2D(0, 0), Point2D(3, 0)),
        (Point2D(8.5, 17), Point2D(8.5, 17)),
    ],
    ids=[
        "partial_edge",
        "diagonal",
        "external",
        "zero_length",
    ],
)
def test_invalid_entrance(entrance):
    with pytest.raises(ValueError):
        compute_parking_inward_yaw(
            Polygon2D(rectangle()),
            entrance,
        )
