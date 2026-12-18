from __future__ import annotations

from dataclasses import dataclass
from math import hypot
from typing import Any


IDENTITY_TOL = 1e-6


class DSUError(RuntimeError):
    pass


class DisjointSet:
    """Deterministic disjoint-set union for geometry point identities."""

    def __init__(self):
        self.parent: dict[tuple, tuple] = {}
        self.rank: dict[tuple, int] = {}

    def add(self, token: tuple) -> None:
        if token not in self.parent:
            self.parent[token] = token
            self.rank[token] = 0

    def find(self, token: tuple) -> tuple:
        if token not in self.parent:
            raise DSUError(f"Unknown token: {token!r}")

        parent = self.parent[token]

        if parent != token:
            self.parent[token] = self.find(parent)

        return self.parent[token]

    def union(self, a: tuple, b: tuple) -> tuple:
        self.add(a)
        self.add(b)

        root_a = self.find(a)
        root_b = self.find(b)

        if root_a == root_b:
            return root_a

        # Deterministic tie-breaking.
        if self.rank[root_a] < self.rank[root_b]:
            root_a, root_b = root_b, root_a

        elif self.rank[root_a] == self.rank[root_b]:
            if repr(root_b) < repr(root_a):
                root_a, root_b = root_b, root_a

        self.parent[root_b] = root_a

        if self.rank[root_a] == self.rank[root_b]:
            self.rank[root_a] += 1

        return root_a

    @property
    def token_count(self) -> int:
        return len(self.parent)

    def component_count(self) -> int:
        return len({self.find(token) for token in self.parent})


@dataclass(frozen=True)
class PointRecord:
    token: tuple
    x: float
    y: float


def distance(a, b) -> float:
    return hypot(
        float(a[0]) - float(b[0]),
        float(a[1]) - float(b[1]),
    )


def create_point_tokens(model: dict[str, Any]):
    """Create one token for every Lanelet boundary and Area vertex."""

    dsu = DisjointSet()
    coordinates: dict[tuple, tuple[float, float]] = {}

    lanelet_keys = set()
    area_ids = set()

    for lanelet in model["lanelets"]:
        source_id = tuple(lanelet["source_lane_id"])

        if source_id in lanelet_keys:
            raise DSUError(f"Duplicate Lanelet source ID: {source_id!r}")

        lanelet_keys.add(source_id)

        for side in ("left_boundary", "right_boundary"):
            points = lanelet[side]

            if len(points) < 2:
                raise DSUError(
                    f"Invalid boundary: {source_id!r}/{side}"
                )

            for index, point in enumerate(points):
                token = ("L", source_id, side, index)

                dsu.add(token)
                coordinates[token] = (
                    float(point[0]),
                    float(point[1]),
                )

    for area in model["areas"]:
        area_id = area["area_id"]

        if area_id in area_ids:
            raise DSUError(f"Duplicate Area ID: {area_id}")

        area_ids.add(area_id)

        polygon = area["polygon"]

        if len(polygon) < 3:
            raise DSUError(f"Invalid Area polygon: {area_id}")

        for index, point in enumerate(polygon):
            token = ("A", area_id, index)

            dsu.add(token)
            coordinates[token] = (
                float(point[0]),
                float(point[1]),
            )

    if len(coordinates) != dsu.token_count:
        raise DSUError("Token/coordinate coverage mismatch")

    return dsu, coordinates


def validate_component_coordinates(
    dsu: DisjointSet,
    coordinates: dict[tuple, tuple[float, float]],
    tolerance: float = IDENTITY_TOL,
):
    """Reject DSU components containing geometrically inconsistent points."""

    components: dict[tuple, list[tuple]] = {}

    for token in dsu.parent:
        root = dsu.find(token)
        components.setdefault(root, []).append(token)

    for root, tokens in components.items():
        reference = coordinates[tokens[0]]

        for token in tokens[1:]:
            error = distance(reference, coordinates[token])

            if error > tolerance:
                raise DSUError(
                    f"Coordinate conflict in component {root!r}: "
                    f"{error:.12g} m"
                )

    return {
        "token_count": dsu.token_count,
        "component_count": len(components),
        "component_sizes": sorted(
            (len(tokens) for tokens in components.values()),
            reverse=True,
        ),
    }


def apply_lanelet_to_lanelet_unions(
    model: dict[str, Any],
    topology: dict[str, Any],
    dsu: DisjointSet,
    coordinates: dict[tuple, tuple[float, float]],
    tolerance: float = IDENTITY_TOL,
):
    """Union Lanelet end boundaries with authoritative/candidate successors."""

    lanelets = {
        tuple(record["source_lane_id"]): record
        for record in model["lanelets"]
    }

    if len(lanelets) != len(model["lanelets"]):
        raise DSUError("Duplicate Lanelet source IDs")

    edges = topology["lanelet_to_lanelet"]
    seen_edges = set()
    union_count = 0
    max_error = 0.0

    for edge in edges:
        source = tuple(edge["source"]["source_lane_id"])
        target = tuple(edge["target"]["source_lane_id"])

        edge_key = (source, target)

        if edge_key in seen_edges:
            raise DSUError(f"Duplicate LL edge: {edge_key!r}")

        seen_edges.add(edge_key)

        if source not in lanelets or target not in lanelets:
            raise DSUError(
                f"Unknown Lanelet in topology edge: {edge_key!r}"
            )

        source_record = lanelets[source]
        target_record = lanelets[target]

        for side in ("left_boundary", "right_boundary"):
            source_points = source_record[side]
            target_points = target_record[side]

            source_index = len(source_points) - 1
            target_index = 0

            source_token = (
                "L", source, side, source_index
            )
            target_token = (
                "L", target, side, target_index
            )

            if source_token not in coordinates:
                raise DSUError(
                    f"Missing source endpoint token: {source_token!r}"
                )

            if target_token not in coordinates:
                raise DSUError(
                    f"Missing target endpoint token: {target_token!r}"
                )

            error = distance(
                coordinates[source_token],
                coordinates[target_token],
            )

            max_error = max(max_error, error)

            if error > tolerance:
                raise DSUError(
                    f"LL endpoint mismatch {edge_key!r}/{side}: "
                    f"{error:.12g} m"
                )

            dsu.union(source_token, target_token)
            union_count += 1

    return {
        "edge_count": len(edges),
        "endpoint_unions": union_count,
        "max_endpoint_error_m": max_error,
    }


def nearest_area_vertex(
    point,
    polygon,
    context: str,
    tolerance: float = IDENTITY_TOL,
    ambiguity_tolerance: float = 1e-9,
):
    """Return the unique nearest original polygon vertex."""

    if len(polygon) < 3:
        raise DSUError(f"{context}: invalid Area polygon")

    distances = [
        distance(point, vertex)
        for vertex in polygon
    ]

    minimum = min(distances)

    if minimum > tolerance:
        raise DSUError(
            f"{context}: nearest Area vertex error "
            f"{minimum:.12g} m"
        )

    matches = [
        index
        for index, error in enumerate(distances)
        if error <= minimum + ambiguity_tolerance
    ]

    if len(matches) != 1:
        raise DSUError(
            f"{context}: ambiguous nearest vertices {matches}"
        )

    return matches[0], minimum


def apply_lanelet_area_unions(
    model: dict[str, Any],
    topology: dict[str, Any],
    dsu: DisjointSet,
    coordinates: dict[tuple, tuple[float, float]],
    tolerance: float = IDENTITY_TOL,
):
    """Apply Lanelet-to-Area and Area-to-Lanelet endpoint unions."""

    lanelets = {
        tuple(record["source_lane_id"]): record
        for record in model["lanelets"]
    }

    areas = {
        record["area_id"]: record
        for record in model["areas"]
    }

    if len(lanelets) != len(model["lanelets"]):
        raise DSUError("Duplicate Lanelet source IDs")

    if len(areas) != len(model["areas"]):
        raise DSUError("Duplicate Area IDs")

    counts = {
        "lanelet_to_area_edges": 0,
        "area_to_lanelet_edges": 0,
        "endpoint_unions": 0,
        "nearest_vertex_checks": 0,
        "max_endpoint_error_m": 0.0,
    }

    seen = {
        "lanelet_to_area": set(),
        "area_to_lanelet": set(),
    }

    def connect(area_id, lanelet_key, side, lanelet_index, context):
        if area_id not in areas:
            raise DSUError(f"{context}: unknown Area {area_id}")

        if lanelet_key not in lanelets:
            raise DSUError(
                f"{context}: unknown Lanelet {lanelet_key!r}"
            )

        area_polygon = areas[area_id]["polygon"]
        lanelet = lanelets[lanelet_key]
        lanelet_point = lanelet[side][lanelet_index]

        vertex_index, error = nearest_area_vertex(
            lanelet_point,
            area_polygon,
            context,
            tolerance=tolerance,
        )

        lanelet_token = (
            "L", lanelet_key, side, lanelet_index
        )
        area_token = (
            "A", area_id, vertex_index
        )

        if lanelet_token not in coordinates:
            raise DSUError(
                f"{context}: missing Lanelet token {lanelet_token!r}"
            )

        if area_token not in coordinates:
            raise DSUError(
                f"{context}: missing Area token {area_token!r}"
            )

        # Validate against the canonical token coordinates as well.
        token_error = distance(
            coordinates[lanelet_token],
            coordinates[area_token],
        )

        if token_error > tolerance:
            raise DSUError(
                f"{context}: token coordinate mismatch "
                f"{token_error:.12g} m"
            )

        dsu.union(lanelet_token, area_token)

        counts["endpoint_unions"] += 1
        counts["nearest_vertex_checks"] += 1
        counts["max_endpoint_error_m"] = max(
            counts["max_endpoint_error_m"],
            error,
            token_error,
        )

    for edge in topology["lanelet_to_area"]:
        lanelet_key = tuple(edge["source"]["source_lane_id"])
        area_id = edge["target"]["area_id"]

        edge_key = (lanelet_key, area_id)

        if edge_key in seen["lanelet_to_area"]:
            raise DSUError(
                f"Duplicate Lanelet-to-Area edge: {edge_key!r}"
            )

        seen["lanelet_to_area"].add(edge_key)

        if lanelet_key not in lanelets:
            raise DSUError(f"Unknown Lanelet: {lanelet_key!r}")

        lanelet = lanelets[lanelet_key]

        for side in ("left_boundary", "right_boundary"):
            connect(
                area_id,
                lanelet_key,
                side,
                len(lanelet[side]) - 1,
                f"Lanelet-to-Area {edge_key!r}/{side}",
            )

        counts["lanelet_to_area_edges"] += 1

    for edge in topology["area_to_lanelet"]:
        area_id = edge["source"]["area_id"]
        lanelet_key = tuple(edge["target"]["source_lane_id"])

        edge_key = (area_id, lanelet_key)

        if edge_key in seen["area_to_lanelet"]:
            raise DSUError(
                f"Duplicate Area-to-Lanelet edge: {edge_key!r}"
            )

        seen["area_to_lanelet"].add(edge_key)

        if lanelet_key not in lanelets:
            raise DSUError(f"Unknown Lanelet: {lanelet_key!r}")

        for side in ("left_boundary", "right_boundary"):
            connect(
                area_id,
                lanelet_key,
                side,
                0,
                f"Area-to-Lanelet {edge_key!r}/{side}",
            )

        counts["area_to_lanelet_edges"] += 1

    return counts


def apply_area_to_area_unions(
    model: dict[str, Any],
    dsu: DisjointSet,
    coordinates: dict[tuple, tuple[float, float]],
    tolerance: float = IDENTITY_TOL,
    key_digits: int = 8,
):
    """Union Area vertices along dynamically detected reversed shared edges."""

    areas = {
        record["area_id"]: record
        for record in model["areas"]
    }

    if len(areas) != len(model["areas"]):
        raise DSUError("Duplicate Area IDs")

    directed = {}
    polygons = {}

    def coordinate_key(point):
        return (
            round(float(point[0]), key_digits),
            round(float(point[1]), key_digits),
        )

    for area_id, record in areas.items():
        polygon = record["polygon"]

        if len(polygon) < 3:
            raise DSUError(f"Invalid Area polygon: {area_id}")

        polygons[area_id] = polygon
        n = len(polygon)

        for i in range(n):
            a = polygon[i]
            b = polygon[(i + 1) % n]

            ka = coordinate_key(a)
            kb = coordinate_key(b)

            if ka == kb:
                raise DSUError(
                    f"Degenerate Area edge: {area_id}/{i}"
                )

            directed.setdefault((ka, kb), []).append(
                (area_id, i)
            )

    shared_pairs = []
    visited = set()

    # Reject non-manifold edges before checking directional ambiguity.
    for (ka, kb), owners in directed.items():
        reverse_owners = directed.get((kb, ka), [])
        if len(owners) + len(reverse_owners) > 2:
            raise DSUError(
                f"Non-manifold Area edge: {(ka, kb)!r}"
            )

    for (ka, kb), owners in directed.items():
        reverse_key = (kb, ka)
        reverse_owners = directed.get(reverse_key, [])

        if len(owners) > 1:
            raise DSUError(
                f"Same-direction shared Area edge: {(ka, kb)!r}"
            )

        if not reverse_owners:
            continue

        if len(reverse_owners) > 1:
            raise DSUError(
                f"Ambiguous reversed Area edge: {reverse_key!r}"
            )

        owner_a = owners[0]
        owner_b = reverse_owners[0]

        if owner_a[0] == owner_b[0]:
            raise DSUError(
                f"Self-overlapping Area edge: {owner_a!r}"
            )

        pair_key = tuple(sorted((owner_a, owner_b)))

        if pair_key in visited:
            continue

        visited.add(pair_key)

        area_a, i = owner_a
        area_b, j = owner_b

        polygon_a = polygons[area_a]
        polygon_b = polygons[area_b]

        next_i = (i + 1) % len(polygon_a)
        next_j = (j + 1) % len(polygon_b)

        # A[i] -> A[i+1] is opposite to B[j] -> B[j+1].
        endpoint_pairs = (
            (i, next_j),
            (next_i, j),
        )

        for index_a, index_b in endpoint_pairs:
            token_a = ("A", area_a, index_a)
            token_b = ("A", area_b, index_b)

            if token_a not in coordinates or token_b not in coordinates:
                raise DSUError(
                    f"Missing Area token: {token_a!r}/{token_b!r}"
                )

            error = distance(
                coordinates[token_a],
                coordinates[token_b],
            )

            if error > tolerance:
                raise DSUError(
                    f"Shared Area endpoint mismatch: {error:.12g} m"
                )

        shared_pairs.append({
            "area_a": area_a,
            "edge_a": i,
            "area_b": area_b,
            "edge_b": j,
            "endpoint_pairs": endpoint_pairs,
        })

    endpoint_unions = 0
    max_error = 0.0

    for pair in shared_pairs:
        area_a = pair["area_a"]
        area_b = pair["area_b"]

        for index_a, index_b in pair["endpoint_pairs"]:
            token_a = ("A", area_a, index_a)
            token_b = ("A", area_b, index_b)

            error = distance(
                coordinates[token_a],
                coordinates[token_b],
            )

            max_error = max(max_error, error)
            dsu.union(token_a, token_b)
            endpoint_unions += 1

    return {
        "shared_edge_pairs": len(shared_pairs),
        "endpoint_unions": endpoint_unions,
        "max_endpoint_error_m": max_error,
        "shared_edges": shared_pairs,
    }


def token_to_json(token):
    """Convert nested tuple tokens into deterministic JSON values."""
    if isinstance(token, tuple):
        return [token_to_json(value) for value in token]
    if isinstance(token, list):
        return [token_to_json(value) for value in token]
    return token


def build_identity_map(model, topology):
    """Build complete deterministic point identities from model topology."""

    dsu, coordinates = create_point_tokens(model)

    ll = apply_lanelet_to_lanelet_unions(
        model, topology, dsu, coordinates
    )
    la = apply_lanelet_area_unions(
        model, topology, dsu, coordinates
    )
    aa = apply_area_to_area_unions(
        model, dsu, coordinates
    )

    coordinate_report = validate_component_coordinates(
        dsu, coordinates
    )

    members = {}

    for token in dsu.parent:
        root = dsu.find(token)
        members.setdefault(root, []).append(token)

    canonical = {}

    for root, tokens in members.items():
        representative = min(tokens, key=repr)

        for token in tokens:
            canonical[token] = representative

    points = []

    for token in sorted(dsu.parent, key=repr):
        representative = canonical[token]
        x, y = coordinates[token]

        points.append({
            "token": token_to_json(token),
            "identity": token_to_json(representative),
            "coordinate": [x, y],
        })

    result = {
        "metadata": {
            "token_count": dsu.token_count,
            "component_count": coordinate_report["component_count"],
            "coordinate_digits": 8,
            "identity_strategy": "lexicographically_smallest_token",
        },
        "summary": {
            "lanelet_to_lanelet_edges": ll["edge_count"],
            "lanelet_to_lanelet_unions": ll["endpoint_unions"],
            "lanelet_to_area_edges": la["lanelet_to_area_edges"],
            "area_to_lanelet_edges": la["area_to_lanelet_edges"],
            "lanelet_area_unions": la["endpoint_unions"],
            "area_shared_edge_pairs": aa["shared_edge_pairs"],
            "area_endpoint_unions": aa["endpoint_unions"],
            "max_area_endpoint_error_m": aa["max_endpoint_error_m"],
        },
        "points": points,
    }

    return result
