import json
import os
from pathlib import Path
from collections import deque

from config_loader import load_config
from io_utils import read_json

import lanelet2.io as lanelet_io
import lanelet2.projection as projection
import lanelet2.routing as routing
import lanelet2.traffic_rules as traffic_rules


CONFIG_FILE = os.environ.get("AVP_CONFIG_FILE")
OUTPUT_DIR = os.environ.get("AVP_OUTPUT_DIR")

if not CONFIG_FILE or not OUTPUT_DIR:
    raise RuntimeError(
        "AVP_CONFIG_FILE and AVP_OUTPUT_DIR are required"
    )

PIPELINE_CONFIG = load_config(CONFIG_FILE)
OUTPUT_DIR = Path(os.path.abspath(os.path.expanduser(OUTPUT_DIR)))

OSM_FILE = OUTPUT_DIR / "metadrive_lanelet2_candidate_fine.osm"
MANIFEST_FILE = OUTPUT_DIR / "metadrive_lanelet2_authoritative_topology_fine.json"


def normalize_source_id(value):
    """Convert JSON list or tuple to a canonical MetaDrive lane ID."""
    if isinstance(value, str):
        value = json.loads(value)

    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"Invalid source lane ID: {value!r}")

    return (str(value[0]), str(value[1]), int(value[2]))


def source_id_text(source_id):
    """Readable representation for diagnostics."""
    return json.dumps(list(source_id), ensure_ascii=False)


class Lanelet2RoutingAdapter:

    def __init__(self, osm_file=OSM_FILE, manifest_file=MANIFEST_FILE):
        self.osm_file = Path(osm_file)
        self.manifest_file = Path(manifest_file)

        if not self.osm_file.is_file():
            raise FileNotFoundError(
                f"OSM file not found: {self.osm_file}"
            )

        if not self.manifest_file.is_file():
            raise FileNotFoundError(
                f"Authoritative manifest not found: {self.manifest_file}"
            )

        self.manifest = read_json(self.manifest_file)

        origin = lanelet_io.Origin(0.0, 0.0, 0.0)
        projector = projection.LocalCartesianProjector(origin)

        self.lanelet_map = lanelet_io.load(
            str(self.osm_file), projector
        )

        # This traffic-rule profile is retained from the API smoke test.
        # The authoritative transition whitelist comes from the Manifest.
        rules = traffic_rules.create("de", "vehicle")
        self.routing_graph = routing.RoutingGraph(
            self.lanelet_map, rules
        )

        # MetaDrive source ID <-> Lanelet2 numeric ID.
        self.source_to_lanelet = {}
        self.lanelet_id_to_source = {}

        for lanelet in self.lanelet_map.laneletLayer:
            attributes = dict(lanelet.attributes)

            if "source_lane_id" not in attributes:
                raise RuntimeError(
                    f"Lanelet {lanelet.id} has no source_lane_id"
                )

            source_id = normalize_source_id(
                attributes["source_lane_id"]
            )

            if source_id in self.source_to_lanelet:
                raise RuntimeError(
                    f"Duplicate source_lane_id: {source_id_text(source_id)}"
                )

            self.source_to_lanelet[source_id] = lanelet
            self.lanelet_id_to_source[lanelet.id] = source_id

        # Authoritative Lanelet -> Lanelet edges.
        self.allowed_adjacency = {
            source_id: set()
            for source_id in self.source_to_lanelet
        }

        for edge in self.manifest["lanelet_to_lanelet"]:
            source_id = normalize_source_id(
                edge["source"]["source_lane_id"]
            )
            target_id = normalize_source_id(
                edge["target"]["source_lane_id"]
            )

            if source_id not in self.source_to_lanelet:
                raise RuntimeError(
                    f"Unknown source Lanelet: {source_id_text(source_id)}"
                )

            if target_id not in self.source_to_lanelet:
                raise RuntimeError(
                    f"Unknown target Lanelet: {source_id_text(target_id)}"
                )

            self.allowed_adjacency[source_id].add(target_id)

        # Build the OSM Area ID index before validating Area access.
        self.source_area_to_area = {}

        for area in self.lanelet_map.areaLayer:
            attributes = dict(area.attributes)

            if "source_area_id" not in attributes:
                raise RuntimeError(
                    f"Area {area.id} has no source_area_id"
                )

            area_id = attributes["source_area_id"]

            if not area_id:
                raise RuntimeError(
                    f"Area {area.id} has an empty source_area_id"
                )

            if area_id in self.source_area_to_area:
                raise RuntimeError(
                    f"Duplicate source_area_id: {area_id}"
                )

            self.source_area_to_area[area_id] = area

        # Area access relationships are kept separate from Lanelet routing.
        self.area_entries = {}
        self.area_exits = {}

        for edge in self.manifest["lanelet_to_area"]:
            lane_id = normalize_source_id(
                edge["source"]["source_lane_id"]
            )
            area_id = edge["target"]["area_id"]

            if lane_id not in self.source_to_lanelet:
                raise RuntimeError(
                    f"Unknown Lanelet in lanelet_to_area: "
                    f"{source_id_text(lane_id)}"
                )

            if area_id not in self.source_area_to_area:
                raise RuntimeError(
                    f"Unknown Area in lanelet_to_area: {area_id}"
                )

            self.area_entries.setdefault(area_id, set()).add(lane_id)

        for edge in self.manifest["area_to_lanelet"]:
            area_id = edge["source"]["area_id"]
            lane_id = normalize_source_id(
                edge["target"]["source_lane_id"]
            )

            if area_id not in self.source_area_to_area:
                raise RuntimeError(
                    f"Unknown Area in area_to_lanelet: {area_id}"
                )

            if lane_id not in self.source_to_lanelet:
                raise RuntimeError(
                    f"Unknown Lanelet in area_to_lanelet: "
                    f"{source_id_text(lane_id)}"
                )

            self.area_exits.setdefault(area_id, set()).add(lane_id)

        self._validate_against_routing_graph()

    def _validate_against_routing_graph(self):
        """Compare authoritative edges with Lanelet2's geometric graph."""
        self.raw_following = {
            source_id: set()
            for source_id in self.source_to_lanelet
        }

        for source_id, lanelet in self.source_to_lanelet.items():
            following_lanelets = self.routing_graph.following(lanelet)

            for target_lanelet in following_lanelets:
                target_id = normalize_source_id(
                    dict(target_lanelet.attributes)["source_lane_id"]
                )
                self.raw_following[source_id].add(target_id)

        expected_edges = {
            (source, target)
            for source, targets in self.allowed_adjacency.items()
            for target in targets
        }

        actual_edges = {
            (source, target)
            for source, targets in self.raw_following.items()
            for target in targets
        }

        self.missing_from_routing_graph = expected_edges - actual_edges
        self.excluded_geometric_edges = actual_edges - expected_edges

        # An authoritative edge missing from RoutingGraph is a hard error.
        if self.missing_from_routing_graph:
            details = [
                (source_id_text(s), source_id_text(t))
                for s, t in sorted(self.missing_from_routing_graph)
            ]
            raise RuntimeError(
                "Some authoritative edges are absent from Lanelet2 "
                f"RoutingGraph: {details}"
            )

    def allowed_following(self, source_lane_id):
        """Return only authoritative successor IDs."""
        source_id = normalize_source_id(source_lane_id)

        if source_id not in self.allowed_adjacency:
            raise KeyError(
                f"Unknown Lanelet: {source_id_text(source_id)}"
            )

        return sorted(
            self.allowed_adjacency[source_id],
            key=source_id_text
        )

    def is_transition_allowed(self, source_lane_id, target_lane_id):
        """Check whether a direct transition is in the authoritative list."""
        source_id = normalize_source_id(source_lane_id)
        target_id = normalize_source_id(target_lane_id)

        return target_id in self.allowed_adjacency.get(source_id, set())

    def shortest_path(self, start_lane_id, goal_lane_id):
        """BFS path over authoritative Lanelet -> Lanelet edges only."""
        start = normalize_source_id(start_lane_id)
        goal = normalize_source_id(goal_lane_id)

        if start not in self.source_to_lanelet:
            raise KeyError(f"Unknown start Lanelet: {source_id_text(start)}")

        if goal not in self.source_to_lanelet:
            raise KeyError(f"Unknown goal Lanelet: {source_id_text(goal)}")

        queue = deque([start])
        parent = {start: None}

        while queue:
            current = queue.popleft()

            if current == goal:
                path = []
                node = goal

                while node is not None:
                    path.append(node)
                    node = parent[node]

                return list(reversed(path))

            for neighbor in self.allowed_adjacency[current]:
                if neighbor not in parent:
                    parent[neighbor] = current
                    queue.append(neighbor)

        return None

    def parking_entries(self, area_id):
        """Lanelets that enter a parking Area."""
        if area_id not in self.area_entries:
            raise KeyError(f"Unknown parking Area: {area_id}")

        return sorted(
            self.area_entries[area_id],
            key=source_id_text
        )

    def parking_exits(self, area_id):
        """Lanelets that leave a parking Area."""
        if area_id not in self.area_exits:
            raise KeyError(f"Unknown parking Area: {area_id}")

        return sorted(
            self.area_exits[area_id],
            key=source_id_text
        )


def main():
    adapter = Lanelet2RoutingAdapter()

    allowed_count = sum(
        len(targets)
        for targets in adapter.allowed_adjacency.values()
    )

    raw_count = sum(
        len(targets)
        for targets in adapter.raw_following.values()
    )

    print("========== ADAPTER VALIDATION ==========")
    print(f"OSM Lanelets: {len(adapter.source_to_lanelet)}")
    print(f"OSM Areas: {len(adapter.lanelet_map.areaLayer)}")
    print(f"Authoritative transitions: {allowed_count}")
    print(f"Raw RoutingGraph transitions: {raw_count}")
    print(
        "Excluded geometric transitions: "
        f"{len(adapter.excluded_geometric_edges)}"
    )
    print(
        "Missing authoritative transitions: "
        f"{len(adapter.missing_from_routing_graph)}"
    )

    print("\n========== PARKING ACCESS ==========")
    for area_id in sorted(adapter.area_entries):
        entries = adapter.parking_entries(area_id)
        exits = adapter.parking_exits(area_id)

        print(f"\n{area_id}")
        print("  Entries:")
        for lane_id in entries:
            print("   ", source_id_text(lane_id))

        print("  Exits:")
        for lane_id in exits:
            print("   ", source_id_text(lane_id))

    print("\n========== VALIDATION CHECKS ==========")

    summary = adapter.manifest["summary"]

    expected_lanelet_count = summary["lanelet_count"]
    expected_area_count = summary["area_count"]
    expected_authoritative_edges = (
        summary["accepted_lanelet_to_lanelet_edges"]
    )

    expected_area_ids = {
        edge["target"]["area_id"]
        for edge in adapter.manifest["lanelet_to_area"]
    }

    actual_area_ids = (
        set(adapter.area_entries) | set(adapter.area_exits)
    )

    checks = {
        "lanelet_count_matches_manifest":
            len(adapter.source_to_lanelet) == expected_lanelet_count,
        "authoritative_edges_match_manifest":
            allowed_count == expected_authoritative_edges,
        "no_missing_authoritative_edges":
            len(adapter.missing_from_routing_graph) == 0,
        "raw_edges_partitioned":
            raw_count == allowed_count
            + len(adapter.excluded_geometric_edges),
        "parking_area_count_matches_manifest":
            len(adapter.area_entries) == expected_area_count
            and len(adapter.area_exits) == expected_area_count,
        "parking_area_ids_match_manifest":
            actual_area_ids == expected_area_ids,
        "two_entries_and_exits_per_area": all(
            len(adapter.parking_entries(area_id)) == 2
            and len(adapter.parking_exits(area_id)) == 2
            for area_id in expected_area_ids
        ),
    }

    for name, passed in checks.items():
        print(f"[{'PASS' if passed else 'FAIL'}] {name}")

    print(
        "\nFINAL STATUS:",
        "ADAPTER_VALIDATED"
        if all(checks.values())
        else "REVIEW_REQUIRED"
    )

    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
