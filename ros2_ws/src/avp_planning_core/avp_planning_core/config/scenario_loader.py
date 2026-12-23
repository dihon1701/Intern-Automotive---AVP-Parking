"""Strict YAML loading for static AVP scenarios."""

import hashlib

from pathlib import Path

import yaml

from ..models.enums import ParkingMode

from ..models.geometry import (
    Point2D,
    Polygon2D,
)

from ..models.scenario import (
    ParkedVehicleSpec,
    FixedObstacleSpec,
    ScenarioConfig,
)

from .loader import (
    ConfigurationLoadError,
    _StrictSafeLoader,
    _validate_schema,
)


_SCENARIO_FIELDS = {
    "scenario_id",
    "map_id",
    "parked_vehicles",
    "fixed_obstacles",
}

_PARKED_VEHICLE_FIELDS = {
    "obstacle_id",
    "parking_id",
    "parking_mode",
}

_FIXED_OBSTACLE_FIELDS = {
    "obstacle_id",
    "boundary",
}


def _require_mapping(value, context: str) -> dict:
    """Require a YAML mapping."""

    if type(value) is not dict:
        raise ValueError(
            f"{context} must be a mapping"
        )

    return value


def _require_list(value, context: str) -> list:
    """Require a YAML sequence."""

    if type(value) is not list:
        raise ValueError(
            f"{context} must be a list"
        )

    return value


def _parse_parking_mode(value) -> ParkingMode:
    """Convert an exact enum name into ParkingMode."""

    if type(value) is not str:
        raise TypeError(
            "parking_mode must be a ParkingMode name"
        )

    try:

        return ParkingMode[value]

    except KeyError as exc:

        allowed = ", ".join(
            item.name
            for item in ParkingMode
        )

        raise ValueError(
            f"Invalid parking_mode {value!r}; "
            f"expected one of: {allowed}"
        ) from exc


def _parse_boundary(value) -> Polygon2D:
    """Parse a polygon exterior in map coordinates."""

    coordinates = _require_list(
        value,
        "boundary",
    )

    points = []

    for index, coordinate in enumerate(coordinates):

        coordinate = _require_list(
            coordinate,
            f"boundary[{index}]",
        )

        if len(coordinate) != 2:
            raise ValueError(
                f"boundary[{index}] must contain "
                "exactly two coordinates"
            )

        points.append(
            Point2D(
                coordinate[0],
                coordinate[1],
            )
        )

    # Normalize an explicitly closed exterior ring
    # into the canonical open vertex sequence.

    if (
        len(points) >= 2
        and points[0] == points[-1]
    ):
        points.pop()

    return Polygon2D(
        exterior=tuple(points),
    )


def _parse_parked_vehicle(
    path: Path,
    value,
    index: int,
) -> ParkedVehicleSpec:

    context = f"parked_vehicles[{index}]"

    try:

        data = _require_mapping(
            value,
            context,
        )

        _validate_schema(
            path,
            data,
            _PARKED_VEHICLE_FIELDS,
        )

        return ParkedVehicleSpec(
            obstacle_id=data["obstacle_id"],
            parking_id=data["parking_id"],
            parking_mode=_parse_parking_mode(
                data["parking_mode"]
            ),
        )

    except (TypeError, ValueError) as exc:

        raise ValueError(
            f"{context}: {exc}"
        ) from exc


def _parse_fixed_obstacle(
    path: Path,
    value,
    index: int,
) -> FixedObstacleSpec:

    context = f"fixed_obstacles[{index}]"

    try:

        data = _require_mapping(
            value,
            context,
        )

        _validate_schema(
            path,
            data,
            _FIXED_OBSTACLE_FIELDS,
        )

        return FixedObstacleSpec(
            obstacle_id=data["obstacle_id"],
            boundary=_parse_boundary(
                data["boundary"]
            ),
        )

    except (TypeError, ValueError) as exc:

        raise ValueError(
            f"{context}: {exc}"
        ) from exc


def load_scenario(
    path: str | Path,
) -> ScenarioConfig:
    """Load an immutable scenario from strict YAML.

    The SHA256 digest is computed from the same bytes
    that are decoded and parsed.

    Map-dependent validation and polygon topology
    validation are performed during obstacle generation.
    """

    path = Path(path)

    try:

        raw = path.read_bytes()

        scenario_sha256 = hashlib.sha256(
            raw
        ).hexdigest()

        data = yaml.load(
            raw.decode("utf-8"),
            Loader=_StrictSafeLoader,
        )

        data = _require_mapping(
            data,
            "YAML root",
        )

        _validate_schema(
            path,
            data,
            _SCENARIO_FIELDS,
        )

        parked_data = _require_list(
            data["parked_vehicles"],
            "parked_vehicles",
        )

        fixed_data = _require_list(
            data["fixed_obstacles"],
            "fixed_obstacles",
        )

        parked_vehicles = tuple(
            _parse_parked_vehicle(
                path,
                value,
                index,
            )
            for index, value in enumerate(parked_data)
        )

        fixed_obstacles = tuple(
            _parse_fixed_obstacle(
                path,
                value,
                index,
            )
            for index, value in enumerate(fixed_data)
        )

        return ScenarioConfig(
            scenario_id=data["scenario_id"],
            map_id=data["map_id"],
            parked_vehicles=parked_vehicles,
            fixed_obstacles=fixed_obstacles,
            scenario_sha256=scenario_sha256,
        )

    except ConfigurationLoadError:

        raise

    except (
        OSError,
        UnicodeError,
        yaml.YAMLError,
        TypeError,
        ValueError,
    ) as exc:

        raise ConfigurationLoadError(
            f"{path}: {exc}"
        ) from exc
