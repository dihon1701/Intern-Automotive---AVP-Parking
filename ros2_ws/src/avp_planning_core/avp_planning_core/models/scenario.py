"""Immutable scenario configuration models for AVP planning."""

import re

from dataclasses import dataclass

from .enums import ParkingMode
from .geometry import Polygon2D


def _validate_identifier(value, name: str) -> None:
    """Validate a non-empty string identifier."""

    if type(value) is not str:
        raise TypeError(
            f"{name} must be a string"
        )

    if not value.strip():
        raise ValueError(
            f"{name} must not be empty"
        )


def _validate_tuple(values, item_type, name: str) -> None:
    """Validate an immutable collection of typed objects."""

    if type(values) is not tuple:
        raise TypeError(
            f"{name} must be a tuple"
        )

    if not all(
        type(value) is item_type
        for value in values
    ):
        raise TypeError(
            f"All {name} entries must be "
            f"{item_type.__name__} objects"
        )


@dataclass(frozen=True, slots=True)
class ParkedVehicleSpec:
    """Specification of a vehicle parked in a parking area."""

    obstacle_id: str
    parking_id: str
    parking_mode: ParkingMode

    def __post_init__(self) -> None:

        _validate_identifier(
            self.obstacle_id,
            "obstacle_id",
        )

        _validate_identifier(
            self.parking_id,
            "parking_id",
        )

        if type(self.parking_mode) is not ParkingMode:
            raise TypeError(
                "parking_mode must be a ParkingMode"
            )


@dataclass(frozen=True, slots=True)
class FixedObstacleSpec:
    """Specification of a fixed obstacle in map coordinates.

    Geometric validity is checked during obstacle generation.
    """

    obstacle_id: str
    boundary: Polygon2D

    def __post_init__(self) -> None:

        _validate_identifier(
            self.obstacle_id,
            "obstacle_id",
        )

        if type(self.boundary) is not Polygon2D:
            raise TypeError(
                "boundary must be a Polygon2D"
            )


@dataclass(frozen=True, slots=True)
class ScenarioConfig:
    """Immutable configuration of a static parking scenario."""

    scenario_id: str
    map_id: str

    parked_vehicles: tuple[ParkedVehicleSpec, ...]
    fixed_obstacles: tuple[FixedObstacleSpec, ...]

    scenario_sha256: str

    def __post_init__(self) -> None:

        _validate_identifier(
            self.scenario_id,
            "scenario_id",
        )

        _validate_identifier(
            self.map_id,
            "map_id",
        )

        _validate_tuple(
            self.parked_vehicles,
            ParkedVehicleSpec,
            "parked_vehicles",
        )

        _validate_tuple(
            self.fixed_obstacles,
            FixedObstacleSpec,
            "fixed_obstacles",
        )

        if type(self.scenario_sha256) is not str:
            raise TypeError(
                "scenario_sha256 must be a string"
            )

        if re.fullmatch(
            r"[0-9a-f]{64}",
            self.scenario_sha256,
        ) is None:
            raise ValueError(
                "scenario_sha256 must be a lowercase "
                "SHA256 digest"
            )

        # Obstacle identifiers must be globally unique
        # across parked vehicles and fixed obstacles.

        obstacle_ids = tuple(
            vehicle.obstacle_id
            for vehicle in self.parked_vehicles
        ) + tuple(
            obstacle.obstacle_id
            for obstacle in self.fixed_obstacles
        )

        if len(set(obstacle_ids)) != len(obstacle_ids):
            raise ValueError(
                "Duplicate obstacle identifiers"
            )

        # A parking area may contain at most one
        # explicitly declared parked vehicle.

        parking_ids = tuple(
            vehicle.parking_id
            for vehicle in self.parked_vehicles
        )

        if len(set(parking_ids)) != len(parking_ids):
            raise ValueError(
                "Multiple parked vehicles assigned "
                "to the same parking area"
            )
