"""Persistent coverage of repository-backed map marker construction."""
from collections import Counter
from pathlib import Path
import pytest
from visualization_msgs.msg import Marker
from avp_planning_core.config.loader import load_vehicle_parameters
from avp_planning_core.map.lanelet_map_repository import LaneletMapRepository
from avp_planning.visualization import map_marker_builder as builder
from avp_planning.visualization.polygon_triangulation import PolygonTriangulationError

EXPECTED = {
    "lanelet_boundaries": 20, "lanelet_centerlines": 10, "lanelet_labels": 10,
    "maneuver_region": 1, "maneuver_region_outline": 1,
    "parking_boundaries": 12, "parking_entrances": 12, "parking_labels": 12,
    "parking_orientation": 12, "parking_surfaces": 12,
    "road_region": 1, "road_region_outline": 1,
    "static_obstacle_outlines": 4, "static_obstacles": 4,
}
FILL_TRIANGLES = {"road_region": 12, "maneuver_region": 15,
                  "parking_surfaces": 24, "static_obstacles": 8}


@pytest.fixture(scope="module")
def repository():
    root = next(p for p in Path(__file__).resolve().parents
                if (p / "simulation/maps/avp_parking_v1/avp_parking_v1.osm").is_file())
    base = root / "simulation/maps/avp_parking_v1"
    return LaneletMapRepository(
        map_path=base / "avp_parking_v1.osm",
        scenario_path=base / "scenarios/default.yaml",
        vehicle_params=load_vehicle_parameters(
            root / "ros2_ws/src/avp_planning/config/vehicle_params.yaml"),
        map_id="avp_parking_v1", map_version="1.0.0", frame_id="map",
        origin_latitude=0.0, origin_longitude=0.0, origin_altitude=0.0,
    )


@pytest.fixture(scope="module")
def markers(repository):
    return builder.build_map_markers(repository.get_map_context(),
                                     repository.get_lanelet_map()).markers


def test_namespaces_and_unique_identity(markers):
    assert len(markers) == 112
    assert Counter(m.ns for m in markers) == EXPECTED
    assert len({(m.ns, m.id) for m in markers}) == len(markers)


def test_static_marker_headers(markers):
    for m in markers:
        assert m.header.frame_id == "map"
        assert m.header.stamp.sec == m.header.stamp.nanosec == 0
        assert m.action == Marker.ADD
        assert m.lifetime.sec == m.lifetime.nanosec == 0


def test_triangle_counts(markers):
    triangles = Counter()
    for m in markers:
        if m.type == Marker.TRIANGLE_LIST:
            assert len(m.points) > 0 and len(m.points) % 3 == 0
            triangles[m.ns] += len(m.points) // 3
    assert triangles == FILL_TRIANGLES


def test_parking_and_lanelet_labels(markers):
    parking = [m.text for m in markers if m.ns == "parking_labels"]
    lanes = [m.text for m in markers if m.ns == "lanelet_labels"]
    assert len(set(parking)) == 12
    assert all(any(f"P{i:02d}" in label for label in parking) for i in range(1, 13))
    assert len(set(lanes)) == 10
    for lane in range(101, 106):
        assert any(str(lane) in label for label in lanes)
        assert any(str(lane + 100) in label for label in lanes)


def test_occupancy_color_inventory(markers):
    colors = Counter((m.color.r, m.color.g, m.color.b, m.color.a)
                     for m in markers if m.ns == "parking_surfaces")
    assert sorted(colors.values()) == [4, 8]


def test_entrance_and_orientation_inventory(markers):
    entrances = [m for m in markers if m.ns == "parking_entrances"]
    orientations = [m for m in markers if m.ns == "parking_orientation"]
    assert len(entrances) == len(orientations) == 12
    assert all(len(m.points) == 2 for m in entrances)
    assert all(m.type == Marker.ARROW and len(m.points) == 2 for m in orientations)
    for m in orientations:
        a, b = m.points
        assert abs(((a.x-b.x)**2 + (a.y-b.y)**2)**0.5 - 1.5) < 1e-8


def test_deterministic_generation(repository, markers):
    next_markers = builder.build_map_markers(repository.get_map_context(),
                                          repository.get_lanelet_map()).markers
    assert next_markers == markers


def test_triangulation_failure_retains_safe_outlines(repository, monkeypatch):
    def reject(_polygon):
        raise PolygonTriangulationError("synthetic test failure")
    monkeypatch.setattr(builder, "triangulate_polygon", reject)
    with pytest.warns(RuntimeWarning):
        fallback = builder.build_map_markers(repository.get_map_context(),
                                             repository.get_lanelet_map()).markers
    expected = {ns: n for ns, n in EXPECTED.items() if ns not in FILL_TRIANGLES}
    assert Counter(m.ns for m in fallback) == expected
    assert len(fallback) == 94
