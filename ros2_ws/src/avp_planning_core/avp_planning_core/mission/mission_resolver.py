"""Parking and unparking mission resolution interface."""

from typing import Protocol

from ..models.map_context import MapContext
from ..models.mission import MissionRequest, ResolvedMission
from ..models.vehicle import VehicleParameters


class MissionResolver(Protocol):
    """Resolve a mission against the map and vehicle geometry.

    Goal poses use the rear axle center reference.

    Implementations must not silently accept invalid
    missions or fabricate resolved missions.

    Concrete mission resolution is deferred to PP03.
    """

    def resolve(
        self,
        mission: MissionRequest,
        map_context: MapContext,
        vehicle_params: VehicleParameters,
    ) -> ResolvedMission:
        """Return a resolved mission for valid inputs.

        Failure handling is finalized with the mission
        resolution implementation.
        """
        ...
