"""Planning request identity and immutable planning inputs."""

import re

from dataclasses import dataclass


def _validate_sha256(value, name: str) -> None:

    if type(value) is not str:
        raise TypeError(
            f"{name} must be a string"
        )

    if re.fullmatch(r"[0-9a-f]{64}", value) is None:
        raise ValueError(
            f"{name} must be a lowercase SHA256 digest"
        )


@dataclass(frozen=True, slots=True)
class RequestContext:
    """Immutable identity of planning request inputs.

    Fingerprints identify the map, scenario and
    planning configuration used by the request.

    Hash computation and cross-model consistency
    validation belong to request construction.
    """

    request_id: str

    map_sha256: str
    scenario_sha256: str
    config_sha256: str

    created_at_ns: int

    def __post_init__(self) -> None:

        if type(self.request_id) is not str:
            raise TypeError(
                "request_id must be a string"
            )

        if not self.request_id.strip():
            raise ValueError(
                "request_id must not be empty"
            )

        for name in (
            "map_sha256",
            "scenario_sha256",
            "config_sha256",
        ):
            _validate_sha256(
                getattr(self, name),
                name,
            )

        if type(self.created_at_ns) is not int:
            raise TypeError(
                "created_at_ns must be a built-in integer"
            )

        if self.created_at_ns < 0:
            raise ValueError(
                "created_at_ns must be non-negative"
            )



# Concrete request binding introduced in PP04.

from .map_context import MapContext
from .mission import ResolvedMission
from .vehicle import VehicleState

from ..config.configuration import PlanningConfiguration
from ..config.fingerprint import planning_config_sha256


@dataclass(frozen=True, slots=True)
class PlanningRequest:
    """Immutable input contract for the planning algorithms.

    Identity fingerprints must match the supplied environment
    and configuration.

    This is a structural request contract, not a geometric
    or collision-free planning certification.
    """

    context: RequestContext
    start_state: VehicleState
    resolved_mission: ResolvedMission
    map_context: MapContext
    configuration: PlanningConfiguration
    state_received_ns: int

    def __post_init__(self) -> None:

        expected_types = (
            ("context", RequestContext),
            ("start_state", VehicleState),
            ("resolved_mission", ResolvedMission),
            ("map_context", MapContext),
            ("configuration", PlanningConfiguration),
        )

        for name, expected_type in expected_types:
            if type(getattr(self, name)) is not expected_type:
                raise TypeError(
                    f"{name} must be {expected_type.__name__}"
                )

        if type(self.state_received_ns) is not int:
            raise TypeError(
                "state_received_ns must be a built-in integer"
            )

        if self.state_received_ns < 0:
            raise ValueError(
                "state_received_ns must be non-negative"
            )

        # Request identity.

        if (
            self.context.request_id
            != self.resolved_mission.mission.request_id
        ):
            raise ValueError("Mission request ID mismatch")

        # Environment identity.

        if (
            self.context.map_sha256
            != self.map_context.metadata.map_sha256
        ):
            raise ValueError("Map fingerprint mismatch")

        if (
            self.context.scenario_sha256
            != self.map_context.scenario_sha256
        ):
            raise ValueError("Scenario fingerprint mismatch")

        # Planning configuration identity.

        expected_config_sha256 = planning_config_sha256(
            self.configuration
        )

        if self.context.config_sha256 != expected_config_sha256:
            raise ValueError("Configuration fingerprint mismatch")

        # Validate mission references against the environment.

        lanelet_ids = set(self.map_context.lanelet_ids)

        if not set(
            self.resolved_mission.approach_lanelet_ids
        ).issubset(lanelet_ids):
            raise ValueError("Unknown approach lanelet ID")

        parking_ids = {
            area.parking_id
            for area in self.map_context.parking_areas
        }

        if not set(
            self.resolved_mission.allowed_parking_ids
        ).issubset(parking_ids):
            raise ValueError("Unknown allowed parking ID")

    @classmethod
    def create(
        cls,
        *,
        start_state: VehicleState,
        resolved_mission: ResolvedMission,
        map_context: MapContext,
        configuration: PlanningConfiguration,
        state_received_ns: int,
        created_at_ns: int,
    ) -> "PlanningRequest":
        """Construct a request using the actual input fingerprints."""

        for name, value, expected_type in (
            ("start_state", start_state, VehicleState),
            ("resolved_mission", resolved_mission, ResolvedMission),
            ("map_context", map_context, MapContext),
            ("configuration", configuration, PlanningConfiguration),
        ):
            if type(value) is not expected_type:
                raise TypeError(
                    f"{name} must be {expected_type.__name__}"
                )

        context = RequestContext(
            request_id=resolved_mission.mission.request_id,
            map_sha256=map_context.metadata.map_sha256,
            scenario_sha256=map_context.scenario_sha256,
            config_sha256=planning_config_sha256(configuration),
            created_at_ns=created_at_ns,
        )

        return cls(
            context=context,
            start_state=start_state,
            resolved_mission=resolved_mission,
            map_context=map_context,
            configuration=configuration,
            state_received_ns=state_received_ns,
        )
