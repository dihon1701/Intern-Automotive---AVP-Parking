"""Persistent integration tests for LaneletMapRepository."""

import hashlib

from pathlib import Path

import pytest

from lanelet2.core import LaneletMap
from lanelet2.routing import RoutingGraph

from shapely.geometry import Polygon
from shapely.ops import unary_union

from avp_planning_core.config.loader import (
    load_vehicle_parameters,
)

from avp_planning_core.map import (
    lanelet_map_repository as repository_module,
)

from avp_planning_core.map.lanelet_map_repository import (
    LaneletMapRepository,
)

from avp_planning_core.map.parking_occupancy import (
    compute_parking_occupancy,
)

from avp_planning_core.models.map_context import (
    MapContext,
    MapMetadata,
)

from avp_planning_core.models.enums import (
    ObstacleType,
    ParkingOccupancy,
)


ROOT = next(
    parent
    for parent in Path(__file__).resolve().parents
    if (
        parent
        / "simulation/maps/avp_parking_v1/avp_parking_v1.osm"
    ).is_file()
)

MAP_PATH = (
    ROOT
    / "simulation/maps/avp_parking_v1/avp_parking_v1.osm"
)

SCENARIO_PATH = (
    ROOT
    / "simulation/maps/avp_parking_v1/scenarios/default.yaml"
)

VEHICLE_PATH = (
    ROOT
    / "ros2_ws/src/avp_planning/config/vehicle_params.yaml"
)

MAP_ID = "avp_parking_v1"
MAP_VERSION = "1.0.0"

EXPECTED_LANELET_IDS = (
    101, 102, 103, 104, 105,
    201, 202, 203, 204, 205,
)

EXPECTED_PARKING_IDS = tuple(
    f"P{index:02d}"
    for index in range(1, 13)
)

EXPECTED_OCCUPIED = {
    "P02", "P04", "P08", "P11"
}

AREA_TOLERANCE = 1e-3


def sha256(path):

    return hashlib.sha256(
        path.read_bytes()
    ).hexdigest()


def region_area(region):

    return unary_union([
        Polygon(
            [
                (point.x, point.y)
                for point in polygon.exterior
            ],
            [
                [
                    (point.x, point.y)
                    for point in ring
                ]
                for ring in polygon.holes
            ],
        )
        for polygon in region.polygons
    ]).area


@pytest.fixture(scope="module")
def vehicle_params():

    return load_vehicle_parameters(VEHICLE_PATH)


@pytest.fixture(scope="module")
def create_repository(vehicle_params):

    def factory(**overrides):

        arguments = {
            "map_path": MAP_PATH,
            "scenario_path": SCENARIO_PATH,
            "vehicle_params": vehicle_params,
            "map_id": MAP_ID,
            "map_version": MAP_VERSION,
        }

        arguments.update(overrides)

        return LaneletMapRepository(**arguments)

    return factory


@pytest.fixture(scope="module")
def repository(create_repository):

    return create_repository()


@pytest.fixture(scope="module")
def context(repository):

    return repository.get_map_context()


# ================================================================
# MR-A - INITIALIZATION AND METADATA
# ================================================================

def test_repository_resource_types(repository):

    assert isinstance(
        repository.get_map_context(),
        MapContext,
    )

    assert isinstance(
        repository.get_lanelet_map(),
        LaneletMap,
    )

    assert isinstance(
        repository.get_routing_graph(),
        RoutingGraph,
    )


def test_map_metadata_identity(context):

    metadata = context.metadata

    assert isinstance(metadata, MapMetadata)
    assert metadata.map_id == MAP_ID
    assert metadata.map_version == MAP_VERSION


def test_map_fingerprint_matches_raw_bytes(context):

    assert context.metadata.map_sha256 == sha256(
        MAP_PATH
    )


def test_frame_and_projection_metadata(context):

    metadata = context.metadata

    assert metadata.frame_id == "map"
    assert metadata.projection_type == "LocalCartesian"

    assert metadata.origin_latitude == 0.0
    assert metadata.origin_longitude == 0.0
    assert metadata.origin_altitude == 0.0


def test_scenario_identity_and_fingerprint(context):

    assert context.scenario_id == (
        "avp_parking_v1_default"
    )

    assert context.scenario_sha256 == sha256(
        SCENARIO_PATH
    )


def test_string_paths_supported(create_repository):

    repository = create_repository(
        map_path=str(MAP_PATH),
        scenario_path=str(SCENARIO_PATH),
    )

    assert repository.get_map_context().metadata.map_id == MAP_ID


# ================================================================
# MR-B - INTEGRATED MAP CONTEXT
# ================================================================

def test_road_lanelet_ids(context):

    assert context.lanelet_ids == EXPECTED_LANELET_IDS


def test_parking_area_ids(context):

    assert tuple(
        area.parking_id
        for area in context.parking_areas
    ) == EXPECTED_PARKING_IDS


@pytest.mark.parametrize(
    "attribute,expected_area",
    [
        ("road_region", 272.0000099343183),
        ("maneuver_region", 464.0000208769426),
    ],
)
def test_integrated_region_area(
    context,
    attribute,
    expected_area,
):

    assert region_area(
        getattr(context, attribute)
    ) == pytest.approx(
        expected_area,
        rel=0.0,
        abs=AREA_TOLERANCE,
    )


def test_static_obstacle_count_and_type(context):

    assert len(context.static_obstacles) == 4

    assert all(
        obstacle.obstacle_type
        is ObstacleType.PARKED_VEHICLE
        for obstacle in context.static_obstacles
    )


def test_static_obstacle_parking_associations(context):

    assert {
        obstacle.parking_id
        for obstacle in context.static_obstacles
    } == EXPECTED_OCCUPIED


def test_parking_approach_references(context):

    assert all(
        set(area.approach_lanelet_ids).issubset(
            context.lanelet_ids
        )
        for area in context.parking_areas
    )


@pytest.mark.parametrize(
    "parking_id",
    EXPECTED_PARKING_IDS,
)
def test_integrated_parking_occupancy(
    context,
    parking_id,
):

    area = next(
        area
        for area in context.parking_areas
        if area.parking_id == parking_id
    )

    expected = (
        ParkingOccupancy.OCCUPIED
        if parking_id in EXPECTED_OCCUPIED
        else ParkingOccupancy.FREE
    )

    assert compute_parking_occupancy(
        area,
        context.static_obstacles,
    ) is expected


def test_empty_scenario_integration(
    create_repository,
    tmp_path,
):

    scenario_path = tmp_path / "empty.yaml"

    scenario_path.write_text(
        "scenario_id: empty_scenario\n"
        "map_id: avp_parking_v1\n"
        "parked_vehicles: []\n"
        "fixed_obstacles: []\n",
        encoding="utf-8",
    )

    repository = create_repository(
        scenario_path=scenario_path
    )

    context = repository.get_map_context()

    assert context.scenario_id == "empty_scenario"
    assert context.scenario_sha256 == sha256(scenario_path)
    assert context.static_obstacles == ()
    assert context.lanelet_ids == EXPECTED_LANELET_IDS
    assert len(context.parking_areas) == 12


def test_fixed_obstacle_scenario_integration(
    create_repository,
    tmp_path,
):

    scenario_path = tmp_path / "fixed.yaml"

    scenario_path.write_text(
        "scenario_id: fixed_scenario\n"
        "map_id: avp_parking_v1\n"
        "parked_vehicles: []\n"
        "fixed_obstacles:\n"
        "  - obstacle_id: fixed_01\n"
        "    boundary:\n"
        "      - [2.0, 7.0]\n"
        "      - [3.0, 7.0]\n"
        "      - [3.0, 8.0]\n"
        "      - [2.0, 8.0]\n",
        encoding="utf-8",
    )

    repository = create_repository(
        scenario_path=scenario_path
    )

    context = repository.get_map_context()

    assert context.scenario_id == "fixed_scenario"
    assert len(context.static_obstacles) == 1

    obstacle = context.static_obstacles[0]

    assert obstacle.obstacle_id == "fixed_01"

    assert (
        obstacle.obstacle_type
        is ObstacleType.FIXED_OBSTACLE
    )

    assert obstacle.parking_id is None


# ================================================================
# MR-C - ROUTING GRAPH
# ================================================================

@pytest.mark.parametrize(
    "start_id,goal_id,expected",
    [
        (
            101, 105,
            (101, 102, 103, 104, 105),
        ),
        (
            205, 201,
            (205, 204, 203, 202, 201),
        ),
        (101, 203, None),
        (105, 101, None),
        (201, 205, None),
    ],
    ids=[
        "eastbound",
        "westbound",
        "disconnected",
        "eastbound-wrong-way",
        "westbound-wrong-way",
    ],
)
def test_routing_graph(
    repository,
    start_id,
    goal_id,
    expected,
):

    lanelet_map = repository.get_lanelet_map()
    graph = repository.get_routing_graph()

    route = graph.getRoute(
        lanelet_map.laneletLayer[start_id],
        lanelet_map.laneletLayer[goal_id],
    )

    if expected is None:

        assert route is None

    else:

        assert route is not None

        assert tuple(
            int(lanelet.id)
            for lanelet in route.shortestPath()
        ) == expected


# ================================================================
# MR-D - RESOURCE OWNERSHIP
# ================================================================

@pytest.mark.parametrize(
    "getter_name",
    [
        "get_map_context",
        "get_lanelet_map",
        "get_routing_graph",
    ],
)
def test_stable_resource_identity(
    repository,
    getter_name,
):

    getter = getattr(repository, getter_name)

    resource = getter()

    assert getter() is resource
    assert getter() is resource


def test_getters_do_not_reload_map(
    repository,
    monkeypatch,
):

    def forbidden_load(*args, **kwargs):

        pytest.fail(
            "Getter attempted to reload the map"
        )

    monkeypatch.setattr(
        repository_module.lanelet2.io,
        "load",
        forbidden_load,
    )

    assert repository.get_map_context() is not None
    assert repository.get_lanelet_map() is not None
    assert repository.get_routing_graph() is not None


# ================================================================
# MR-E - INVALID INPUTS
# ================================================================

@pytest.mark.parametrize(
    "argument,value",
    [
        ("map_path", 123),
        ("map_path", None),
        ("scenario_path", 123),
        ("scenario_path", None),
        ("vehicle_params", None),
        ("vehicle_params", {}),
    ],
)
def test_invalid_constructor_input_rejected(
    create_repository,
    argument,
    value,
):

    with pytest.raises(TypeError):
        create_repository(**{argument: value})


def test_missing_map_file_rejected(
    create_repository,
    tmp_path,
):

    with pytest.raises(FileNotFoundError):
        create_repository(
            map_path=tmp_path / "missing.osm"
        )


def test_map_scenario_identity_mismatch_rejected(
    create_repository,
):

    with pytest.raises(
        ValueError,
        match="Scenario map ID mismatch",
    ):
        create_repository(
            map_id="different_map"
        )


def test_unknown_parking_reference_rejected(
    create_repository,
    tmp_path,
):

    scenario_path = tmp_path / "unknown_parking.yaml"

    scenario_path.write_text(
        "scenario_id: unknown_parking\n"
        "map_id: avp_parking_v1\n"
        "parked_vehicles:\n"
        "  - obstacle_id: parked_01\n"
        "    parking_id: P99\n"
        "    parking_mode: FORWARD\n"
        "fixed_obstacles: []\n",
        encoding="utf-8",
    )

    with pytest.raises(ValueError):
        create_repository(
            scenario_path=scenario_path
        )


# ================================================================
# MR-F - MAP CHANGE DETECTION
# ================================================================

def test_map_change_during_loading_rejected(
    create_repository,
    monkeypatch,
    tmp_path,
):

    # Only a temporary copy may be modified.
    temporary_map = tmp_path / "temporary.osm"

    temporary_map.write_bytes(
        MAP_PATH.read_bytes()
    )

    original_load = repository_module.lanelet2.io.load

    def load_then_modify(path, projector):

        loaded_map = original_load(
            path,
            projector,
        )

        assert Path(path) == temporary_map

        with temporary_map.open("ab") as stream:

            stream.write(
                b"\n<!-- changed during loading -->\n"
            )

        return loaded_map

    monkeypatch.setattr(
        repository_module.lanelet2.io,
        "load",
        load_then_modify,
    )

    with pytest.raises(
        ValueError,
        match="Map file changed during loading",
    ):
        create_repository(
            map_path=temporary_map
        )
