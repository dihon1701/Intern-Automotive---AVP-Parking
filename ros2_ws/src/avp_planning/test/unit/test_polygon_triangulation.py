"""Persistent coverage of polygon fill geometry."""
import pytest
from shapely.geometry import Polygon
from shapely.ops import unary_union
from avp_planning_core.models.geometry import Point2D, Polygon2D
from avp_planning.visualization.polygon_triangulation import (
    PolygonTriangulationError, triangulate_polygon,
)


def ring(coords):
    return tuple(Point2D(x, y) for x, y in coords)


def polygon(coords, holes=()):
    return Polygon2D(ring(coords), tuple(ring(h) for h in holes))


def shape(poly):
    return Polygon([(p.x, p.y) for p in poly.exterior],
                   [[(p.x, p.y) for p in h] for h in poly.holes])


RECT = [(0, 0), (8, 0), (8, 5), (0, 5)]


@pytest.mark.parametrize("poly", [
    polygon(RECT),
    polygon(RECT[::-1]),
    polygon([(0, 0), (8, 0), (8, 3), (4, 3), (4, 6), (0, 6)]),
    polygon([(0, 0), (10, 0), (10, 10), (0, 10)],
            [[(3, 3), (7, 3), (7, 7), (3, 7)]]),
], ids=["convex", "clockwise", "concave", "hole"])
def test_mesh_covers_exact_region_without_overlap(poly):
    source = shape(poly)
    triangles = triangulate_polygon(poly)
    assert triangles
    mesh = []
    for triangle in triangles:
        assert len(triangle) == 3
        tri = Polygon([(p.x, p.y) for p in triangle])
        assert tri.is_valid and tri.area > 0
        mesh.append(tri)
    union = unary_union(mesh)
    assert union.symmetric_difference(source).area <= 1e-9
    assert abs(sum(t.area for t in mesh) - union.area) <= 1e-9


@pytest.mark.parametrize("poly", [
    polygon([(0, 0), (4, 4), (0, 4), (4, 0)]),
    polygon([(0, 0), (1, 0), (2, 0)]),
    polygon(RECT, [[(20, 20), (21, 20), (21, 21), (20, 21)]]),
], ids=["self-intersection", "zero-area", "outside-hole"])
def test_invalid_geometry_rejected(poly):
    with pytest.raises(PolygonTriangulationError):
        triangulate_polygon(poly)


def test_wrong_input_type_rejected():
    with pytest.raises(TypeError):
        triangulate_polygon(None)


def test_deterministic_and_source_preserved():
    poly = polygon(RECT)
    original = poly.exterior, poly.holes
    first = triangulate_polygon(poly)
    assert len(first) == 2
    assert first == triangulate_polygon(poly)
    assert (poly.exterior, poly.holes) == original
