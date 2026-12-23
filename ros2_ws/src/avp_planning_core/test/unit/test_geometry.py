"""Persistent contract tests for immutable geometry models."""

import ast
from dataclasses import FrozenInstanceError, fields, is_dataclass
from decimal import Decimal
from fractions import Fraction
import math
from pathlib import Path
import sys

import pytest

from avp_planning_core.models import geometry
from avp_planning_core.models.enums import MovementDirection
from avp_planning_core.models.geometry import (
    Point2D,
    Polygon2D,
    Pose2D,
)


P0 = Point2D(0, 0)
P1 = Point2D(4, 0)
P2 = Point2D(4, 4)
P3 = Point2D(0, 4)

EXTERIOR = (P0, P1, P2, P3)

HOLE = (
    Point2D(1, 1),
    Point2D(2, 1),
    Point2D(2, 2),
    Point2D(1, 2),
)

SECOND_HOLE = (
    Point2D(3, 1),
    Point2D(3.5, 1),
    Point2D(3.5, 2),
)


# G01: Model structure and defaults.

@pytest.mark.parametrize(
    "model, expected_fields",
    [
        (Point2D, ("x", "y")),
        (Pose2D, ("x", "y", "yaw")),
        (Polygon2D, ("exterior", "holes")),
    ],
)
def test_model_field_contract(model, expected_fields):
    assert is_dataclass(model)
    assert tuple(
        field.name for field in fields(model)
    ) == expected_fields


def test_polygon_default_holes():
    assert Polygon2D(EXTERIOR).holes == ()
    assert fields(Polygon2D)[1].default == ()


# G02: Valid numeric construction.

@pytest.mark.parametrize(
    "x, y",
    [
        (0, 0),
        (5, 3),
        (-5, -3),
        (5.25, -3.75),
        (-0.0, 0.0),
        (1e-300, -1e-300),
        (sys.float_info.max, -sys.float_info.max),
        (10**300, -(10**300)),
    ],
)
def test_point_valid_coordinates(x, y):
    point = Point2D(x, y)

    assert point.x == float(x)
    assert point.y == float(y)
    assert type(point.x) is float
    assert type(point.y) is float


@pytest.mark.parametrize(
    "x, y, yaw",
    [
        (0, 0, 0),
        (5, 3, 0),
        (-5, -3, 0),
        (5.25, -3.75, 0),
        (1e-300, -1e-300, 0),
        (sys.float_info.max, -sys.float_info.max, 0),
    ],
)
def test_pose_valid_coordinates(x, y, yaw):
    pose = Pose2D(x, y, yaw)

    assert pose.x == float(x)
    assert pose.y == float(y)
    assert pose.yaw == 0.0

    assert type(pose.x) is float
    assert type(pose.y) is float
    assert type(pose.yaw) is float


# G03: Invalid numeric types.

class CustomInt(int):
    pass


class CustomFloat(float):
    pass


INVALID_TYPES = [
    pytest.param(True, id="bool-true"),
    pytest.param(False, id="bool-false"),
    pytest.param("1.0", id="string"),
    pytest.param(None, id="none"),
    pytest.param(1 + 2j, id="complex"),
    pytest.param([], id="list"),
    pytest.param((), id="tuple"),
    pytest.param({}, id="dict"),
    pytest.param(Decimal("1.0"), id="decimal"),
    pytest.param(Fraction(1, 2), id="fraction"),
    pytest.param(
        MovementDirection.FORWARD,
        id="int-enum",
    ),
    pytest.param(CustomInt(1), id="int-subclass"),
    pytest.param(CustomFloat(1), id="float-subclass"),
]


@pytest.mark.parametrize("value", INVALID_TYPES)
@pytest.mark.parametrize("field_name", ["x", "y"])
def test_point_invalid_numeric_type(value, field_name):
    arguments = {"x": 0.0, "y": 0.0}
    arguments[field_name] = value

    with pytest.raises(TypeError, match=field_name):
        Point2D(**arguments)


@pytest.mark.parametrize("value", INVALID_TYPES)
@pytest.mark.parametrize(
    "field_name", ["x", "y", "yaw"]
)
def test_pose_invalid_numeric_type(value, field_name):
    arguments = {
        "x": 0.0,
        "y": 0.0,
        "yaw": 0.0,
    }
    arguments[field_name] = value

    with pytest.raises(TypeError, match=field_name):
        Pose2D(**arguments)


# G04: Invalid numeric values.

INVALID_VALUES = [
    pytest.param(float("nan"), id="nan"),
    pytest.param(float("inf"), id="positive-inf"),
    pytest.param(float("-inf"), id="negative-inf"),
    pytest.param(10**1000, id="positive-overflow"),
    pytest.param(-(10**1000), id="negative-overflow"),
]


@pytest.mark.parametrize("value", INVALID_VALUES)
@pytest.mark.parametrize("field_name", ["x", "y"])
def test_point_invalid_numeric_value(value, field_name):
    arguments = {"x": 0.0, "y": 0.0}
    arguments[field_name] = value

    with pytest.raises(ValueError, match=field_name):
        Point2D(**arguments)


@pytest.mark.parametrize("value", INVALID_VALUES)
@pytest.mark.parametrize(
    "field_name", ["x", "y", "yaw"]
)
def test_pose_invalid_numeric_value(value, field_name):
    arguments = {
        "x": 0.0,
        "y": 0.0,
        "yaw": 0.0,
    }
    arguments[field_name] = value

    with pytest.raises(ValueError, match=field_name):
        Pose2D(**arguments)


# G05: Independent yaw normalization references.

@pytest.mark.parametrize(
    "input_yaw, expected",
    [
        (0.0, 0.0),
        (math.pi / 2, math.pi / 2),
        (-math.pi / 2, -math.pi / 2),
        (math.pi, -math.pi),
        (-math.pi, -math.pi),
        (2 * math.pi, 0.0),
        (-2 * math.pi, 0.0),
        (3 * math.pi / 2, -math.pi / 2),
        (-3 * math.pi / 2, math.pi / 2),
        (5 * math.pi / 2, math.pi / 2),
        (-5 * math.pi / 2, -math.pi / 2),
        (3 * math.pi, -math.pi),
        (-3 * math.pi, -math.pi),
        (4 * math.pi, 0.0),
        (-4 * math.pi, 0.0),
        (0.25, 0.25),
        (-0.25, -0.25),
    ],
)
def test_pose_yaw_normalization(input_yaw, expected):
    pose = Pose2D(5, -3, input_yaw)

    assert pose.yaw == pytest.approx(
        expected, abs=1e-12, rel=0
    )

    assert -math.pi <= pose.yaw < math.pi
    assert pose.x == 5.0
    assert pose.y == -3.0


@pytest.mark.parametrize("turns", [-100, -10, -1, 0, 1, 10, 100])
def test_pose_yaw_periodicity(turns):
    pose = Pose2D(
        0, 0, 0.25 + turns * math.tau
    )

    assert pose.yaw == pytest.approx(
        0.25, abs=1e-12, rel=0
    )


# G06: Floating-point boundaries.

BOUNDARY_ANGLES = [
    pytest.param(
        math.nextafter(math.pi, -math.inf),
        id="below-positive-pi",
    ),
    pytest.param(math.pi, id="positive-pi"),
    pytest.param(
        math.nextafter(math.pi, math.inf),
        id="above-positive-pi",
    ),
    pytest.param(
        math.nextafter(-math.pi, -math.inf),
        id="below-negative-pi",
    ),
    pytest.param(-math.pi, id="negative-pi"),
    pytest.param(
        math.nextafter(-math.pi, math.inf),
        id="above-negative-pi",
    ),
    pytest.param(
        math.nextafter(0.0, math.inf),
        id="smallest-positive-angle",
    ),
    pytest.param(
        math.nextafter(0.0, -math.inf),
        id="smallest-negative-angle",
    ),
    pytest.param(1e20, id="large-positive-angle"),
    pytest.param(-1e20, id="large-negative-angle"),
    pytest.param(
        sys.float_info.max,
        id="maximum-finite-angle",
    ),
    pytest.param(
        -sys.float_info.max,
        id="minimum-finite-angle",
    ),
]


@pytest.mark.parametrize("yaw", BOUNDARY_ANGLES)
def test_pose_yaw_boundary_range(yaw):
    pose = Pose2D(0, 0, yaw)

    assert math.isfinite(pose.yaw)
    assert -math.pi <= pose.yaw < math.pi


@pytest.mark.parametrize(
    "yaw",
    [
        math.nextafter(math.pi, -math.inf),
        math.nextafter(math.pi, math.inf),
        math.nextafter(-math.pi, -math.inf),
        math.nextafter(-math.pi, math.inf),
    ],
)
def test_pose_boundary_heading_equivalence(yaw):
    pose = Pose2D(0, 0, yaw)

    assert math.cos(pose.yaw) == pytest.approx(
        math.cos(yaw), abs=1e-12, rel=0
    )

    assert math.sin(pose.yaw) == pytest.approx(
        math.sin(yaw), abs=1e-12, rel=0
    )


@pytest.mark.parametrize(
    "yaw",
    [
        math.nextafter(0.0, math.inf),
        math.nextafter(0.0, -math.inf),
        1e-16,
        -1e-16,
    ],
)
def test_pose_tiny_angle_absolute_accuracy(yaw):
    pose = Pose2D(0, 0, yaw)

    assert pose.yaw == pytest.approx(
        yaw, abs=1e-15, rel=0
    )


# G07: Valid polygon structures.

@pytest.mark.parametrize(
    "exterior, holes",
    [
        (EXTERIOR, ()),
        (EXTERIOR + (P0,), ()),
        (tuple(reversed(EXTERIOR)), ()),
        ((P0, P1, P2), ()),
        (EXTERIOR, (HOLE,)),
        (EXTERIOR, (HOLE, SECOND_HOLE)),
        (EXTERIOR, (HOLE + (HOLE[0],),)),
        (EXTERIOR, (tuple(reversed(HOLE)),)),
        ((P0, P1, P1, P2), ()),
    ],
)
def test_polygon_valid_structure(exterior, holes):
    polygon = Polygon2D(exterior, holes)

    assert polygon.exterior == exterior
    assert polygon.holes == holes
    assert type(polygon.exterior) is tuple
    assert type(polygon.holes) is tuple


# G08: Invalid polygon structures.

@pytest.mark.parametrize(
    "exterior",
    [
        list(EXTERIOR),
        None,
        "invalid",
        123,
        set(EXTERIOR),
    ],
)
def test_polygon_invalid_exterior_type(exterior):
    with pytest.raises(TypeError, match="exterior"):
        Polygon2D(exterior)


@pytest.mark.parametrize(
    "exterior",
    [
        (),
        (P0,),
        (P0, P1),
        (P0, P1, P0),
        (P0, P0, P0),
        (
            Point2D(0, 0),
            Point2D(0, 0),
            Point2D(1, 0),
        ),
    ],
)
def test_polygon_insufficient_exterior_vertices(exterior):
    with pytest.raises(ValueError, match="exterior"):
        Polygon2D(exterior)


@pytest.mark.parametrize(
    "invalid_point",
    [
        (1, 2),
        [1, 2],
        None,
        "point",
        1.0,
        Pose2D(1, 2, 0),
    ],
)
def test_polygon_invalid_exterior_element(invalid_point):
    exterior = (P0, P1, P2, invalid_point)

    with pytest.raises(TypeError, match="exterior"):
        Polygon2D(exterior)


@pytest.mark.parametrize(
    "holes",
    [
        [],
        [HOLE],
        None,
        "invalid",
        123,
    ],
)
def test_polygon_invalid_holes_container(holes):
    with pytest.raises(TypeError, match="holes"):
        Polygon2D(EXTERIOR, holes)


@pytest.mark.parametrize(
    "invalid_ring",
    [
        list(HOLE),
        None,
        "invalid",
        P0,
    ],
)
def test_polygon_invalid_hole_ring_type(invalid_ring):
    with pytest.raises(TypeError, match="holes"):
        Polygon2D(EXTERIOR, (invalid_ring,))


@pytest.mark.parametrize(
    "invalid_ring",
    [
        (),
        (P0,),
        (P0, P1),
        (P0, P1, P0),
        (P0, P0, P0),
    ],
)
def test_polygon_insufficient_hole_vertices(invalid_ring):
    with pytest.raises(ValueError, match="holes"):
        Polygon2D(EXTERIOR, (invalid_ring,))


@pytest.mark.parametrize(
    "invalid_point",
    [
        (1, 2),
        [1, 2],
        None,
        "point",
        Pose2D(1, 2, 0),
    ],
)
def test_polygon_invalid_hole_element(invalid_point):
    invalid_ring = HOLE + (invalid_point,)

    with pytest.raises(TypeError, match="holes"):
        Polygon2D(EXTERIOR, (invalid_ring,))


def test_polygon_validates_every_hole():
    with pytest.raises(ValueError, match=r"holes\[1\]"):
        Polygon2D(EXTERIOR, (HOLE, ()))


# G09: Structural validation is not geometric validation.

def test_polygon_accepts_self_intersection_structurally():
    bow_tie = (P0, P2, P3, P1)

    polygon = Polygon2D(bow_tie)

    assert polygon.exterior == bow_tie


def test_polygon_accepts_collinear_vertices_structurally():
    collinear = (
        Point2D(0, 0),
        Point2D(1, 0),
        Point2D(2, 0),
    )

    polygon = Polygon2D(collinear)

    assert polygon.exterior == collinear


def test_polygon_accepts_external_hole_structurally():
    external_hole = (
        Point2D(10, 10),
        Point2D(11, 10),
        Point2D(11, 11),
    )

    polygon = Polygon2D(
        EXTERIOR, (external_hole,)
    )

    assert polygon.holes == (external_hole,)


def test_polygon_accepts_overlapping_holes_structurally():
    polygon = Polygon2D(
        EXTERIOR, (HOLE, HOLE)
    )

    assert polygon.holes == (HOLE, HOLE)


# G10: Immutability and slots.

@pytest.mark.parametrize(
    "instance, field_name, replacement",
    [
        (Point2D(1, 2), "x", 5.0),
        (Point2D(1, 2), "y", 5.0),
        (Pose2D(1, 2, 0), "x", 5.0),
        (Pose2D(1, 2, 0), "y", 5.0),
        (Pose2D(1, 2, 0), "yaw", 1.0),
        (Polygon2D(EXTERIOR), "exterior", HOLE),
        (Polygon2D(EXTERIOR), "holes", (HOLE,)),
    ],
)
def test_geometry_frozen_fields(
    instance, field_name, replacement
):
    with pytest.raises(FrozenInstanceError):
        setattr(instance, field_name, replacement)


@pytest.mark.parametrize(
    "instance",
    [
        Point2D(1, 2),
        Pose2D(1, 2, 0),
        Polygon2D(EXTERIOR),
    ],
)
def test_geometry_slots(instance):
    assert not hasattr(instance, "__dict__")
    assert type(instance).__dataclass_params__.frozen

    with pytest.raises((AttributeError, TypeError)):
        setattr(instance, "unexpected_field", 1)


@pytest.mark.parametrize(
    "first, second",
    [
        (Point2D(1, 2), Point2D(1.0, 2.0)),
        (Pose2D(1, 2, 0), Pose2D(1.0, 2.0, 0.0)),
        (Polygon2D(EXTERIOR), Polygon2D(EXTERIOR)),
    ],
)
def test_geometry_value_equality_and_hash(first, second):
    assert first == second
    assert hash(first) == hash(second)


# G11: Nested tuple and vertex preservation.

def test_polygon_preserves_ring_objects():
    exterior = EXTERIOR + (P0,)
    holes = (HOLE, SECOND_HOLE)

    polygon = Polygon2D(exterior, holes)

    assert polygon.exterior is exterior
    assert polygon.holes is holes
    assert polygon.holes[0] is HOLE
    assert polygon.holes[1] is SECOND_HOLE


def test_polygon_nested_exterior_is_immutable():
    polygon = Polygon2D(EXTERIOR)

    with pytest.raises(TypeError):
        polygon.exterior[0] = Point2D(10, 10)


def test_polygon_nested_hole_is_immutable():
    polygon = Polygon2D(EXTERIOR, (HOLE,))

    with pytest.raises(TypeError):
        polygon.holes[0][0] = Point2D(10, 10)


def test_polygon_nested_vertex_is_frozen():
    polygon = Polygon2D(EXTERIOR, (HOLE,))

    with pytest.raises(FrozenInstanceError):
        polygon.holes[0][0].x = 10.0


# G12: Production dependency isolation.

def test_geometry_standard_library_dependencies():
    source = Path(geometry.__file__).read_text(
        encoding="utf-8"
    )

    tree = ast.parse(source)

    imported = set()

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported.update(
                alias.name.split(".")[0]
                for alias in node.names
            )
        elif isinstance(node, ast.ImportFrom):
            assert node.level == 0
            assert node.module is not None
            imported.add(node.module.split(".")[0])

    assert imported == {"dataclasses", "math"}
    assert imported <= sys.stdlib_module_names
