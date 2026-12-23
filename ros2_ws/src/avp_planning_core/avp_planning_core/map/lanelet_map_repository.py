"""Concrete Lanelet2 map repository for AVP planning."""

from __future__ import annotations

import hashlib

from pathlib import Path

import lanelet2

from lanelet2.core import LaneletMap
from lanelet2.routing import RoutingGraph

from ..config.scenario_loader import load_scenario

from ..models.map_context import (
    MapContext,
    MapMetadata,
)

from ..models.vehicle import VehicleParameters

from .drivable_region_extractor import (
    extract_road_region,
    extract_maneuver_region,
)

from .parking_area_extractor import (
    extract_parking_areas,
)

from .static_obstacle_generator import (
    generate_static_obstacles,
)


def _compute_map_sha256(
    map_path: Path,
) -> str:
    """Compute the SHA256 digest of the raw map file."""

    return hashlib.sha256(
        map_path.read_bytes()
    ).hexdigest()


class LaneletMapRepository:
    """Load and own a consistent AVP planning map snapshot.

    The map, routing graph and immutable map context
    are constructed once during initialization.

    Consumers must not mutate repository-owned
    Lanelet2 topology.

    Runtime map reload and scenario switching
    are outside the scope of this repository.
    """

    def __init__(
        self,
        map_path: str | Path,
        scenario_path: str | Path,
        vehicle_params: VehicleParameters,
        *,
        map_id: str,
        map_version: str,
        frame_id: str = "map",
        origin_latitude: float = 0.0,
        origin_longitude: float = 0.0,
        origin_altitude: float = 0.0,
    ) -> None:

        # --------------------------------------------------------
        # 1. Validate constructor inputs.
        # --------------------------------------------------------

        if not isinstance(map_path, (str, Path)):
            raise TypeError(
                "map_path must be a str or Path"
            )

        if not isinstance(scenario_path, (str, Path)):
            raise TypeError(
                "scenario_path must be a str or Path"
            )

        if type(vehicle_params) is not VehicleParameters:
            raise TypeError(
                "vehicle_params must be a VehicleParameters"
            )

        map_path = Path(map_path)
        scenario_path = Path(scenario_path)

        # --------------------------------------------------------
        # 2. Compute map fingerprint and construct metadata.
        # --------------------------------------------------------

        map_sha256 = _compute_map_sha256(
            map_path
        )

        metadata = MapMetadata(
            map_id=map_id,
            map_version=map_version,
            map_sha256=map_sha256,
            frame_id=frame_id,
            projection_type="LocalCartesian",
            origin_latitude=origin_latitude,
            origin_longitude=origin_longitude,
            origin_altitude=origin_altitude,
        )

        # --------------------------------------------------------
        # 3. Load Lanelet2 map using the approved projection.
        # --------------------------------------------------------

        origin = lanelet2.io.Origin(
            metadata.origin_latitude,
            metadata.origin_longitude,
            metadata.origin_altitude,
        )

        projector = (
            lanelet2.projection.LocalCartesianProjector(
                origin
            )
        )

        lanelet_map = lanelet2.io.load(
            str(map_path),
            projector,
        )

        # Detect ordinary file changes during map loading.
        if _compute_map_sha256(map_path) != map_sha256:
            raise ValueError(
                "Map file changed during loading"
            )

        # --------------------------------------------------------
        # 4. Construct the Lanelet2 routing graph.
        # --------------------------------------------------------

        traffic_rules = lanelet2.traffic_rules.create(
            lanelet2.traffic_rules.Locations.Germany,
            lanelet2.traffic_rules.Participants.Vehicle,
        )

        routing_graph = RoutingGraph(
            lanelet_map,
            traffic_rules,
        )

        # --------------------------------------------------------
        # 5. Extract road lanelet identities.
        # --------------------------------------------------------

        lanelet_ids = tuple(
            sorted(
                int(lanelet.id)
                for lanelet in lanelet_map.laneletLayer
                if (
                    "subtype" in lanelet.attributes
                    and str(
                        lanelet.attributes["subtype"]
                    ) == "road"
                )
            )
        )

        if not lanelet_ids:
            raise ValueError(
                "Map contains no road lanelets"
            )

        # --------------------------------------------------------
        # 6. Extract parking and drivable regions.
        # --------------------------------------------------------

        parking_areas = extract_parking_areas(
            lanelet_map
        )

        road_region = extract_road_region(
            lanelet_map
        )

        maneuver_region = extract_maneuver_region(
            lanelet_map
        )

        # --------------------------------------------------------
        # 7. Load scenario and generate static obstacles.
        # --------------------------------------------------------

        scenario = load_scenario(
            scenario_path
        )

        static_obstacles = generate_static_obstacles(
            scenario,
            parking_areas,
            vehicle_params,
            map_id=metadata.map_id,
        )

        # --------------------------------------------------------
        # 8. Construct the immutable planning context.
        # --------------------------------------------------------

        map_context = MapContext(
            metadata=metadata,
            lanelet_ids=lanelet_ids,
            parking_areas=parking_areas,
            road_region=road_region,
            maneuver_region=maneuver_region,
            static_obstacles=static_obstacles,
            scenario_id=scenario.scenario_id,
            scenario_sha256=scenario.scenario_sha256,
        )

        # --------------------------------------------------------
        # 9. Publish repository-owned resources only after
        #    successful initialization.
        # --------------------------------------------------------

        self._lanelet_map = lanelet_map
        self._routing_graph = routing_graph
        self._map_context = map_context

    def get_map_context(self) -> MapContext:
        """Return the immutable planning environment."""

        return self._map_context

    def get_lanelet_map(self) -> LaneletMap:
        """Return the repository-owned Lanelet2 map."""

        return self._lanelet_map

    def get_routing_graph(self) -> RoutingGraph:
        """Return the routing graph of the loaded map."""

        return self._routing_graph
