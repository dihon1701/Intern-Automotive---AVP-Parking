"""Build planning requests from interactive AVP scenarios."""

import time

from dataclasses import dataclass, replace
from uuid import uuid4

from ..config.configuration import PlanningConfiguration

from ..models.enums import (
    MissionType,
    ParkingMode,
    MotionPolicy,
    MovementDirection,
)

from ..models.vehicle import VehicleState
from ..models.mission import MissionRequest
from ..models.planning_request import PlanningRequest

from ..map.lanelet_map_repository import (
    LaneletMapRepository,
)

from ..map.static_obstacle_generator import (
    generate_static_obstacles,
)

from ..mission.parking_mission_resolver import (
    ParkingMissionResolver,
)

from ..collision.collision_geometry import (
    CollisionGeometry,
)

from .runtime_scenario_manager import (
    RuntimeScenarioManager,
)


@dataclass(frozen=True, slots=True)
class RuntimePlanningSnapshot:
    """Bind a planning request to a scenario revision."""

    revision: int
    request: PlanningRequest


class RuntimeRequestBuilder:
    """Reuse loaded map geometry and resolve runtime requests."""

    def __init__(
        self,
        *,
        repository: LaneletMapRepository,
        configuration: PlanningConfiguration,
    ):
        self._repository = repository
        self._configuration = configuration

        self._base_context = (
            repository.get_map_context()
        )

        self._resolver = ParkingMissionResolver()

        if (
            configuration.constraints.motion_policy
            is not MotionPolicy.FORWARD_ONLY
        ):
            raise ValueError(
                "Runtime base configuration requires FORWARD_ONLY"
            )

    @property
    def repository(self):
        return self._repository

    @property
    def parking_ids(self):
        return tuple(
            sorted(
                area.parking_id
                for area in
                self._base_context.parking_areas
            )
        )

    def build_map_context(self, scenario):
        """Regenerate obstacles without reloading Lanelet2."""

        base = self._base_context

        obstacles = generate_static_obstacles(
            scenario,
            base.parking_areas,
            self._configuration.vehicle_params,
            map_id=base.metadata.map_id,
        )

        return replace(
            base,
            static_obstacles=obstacles,
            scenario_id=scenario.scenario_id,
            scenario_sha256=scenario.scenario_sha256,
        )

    def build(
        self,
        manager: RuntimeScenarioManager,
        *,
        timestamp_ns=None,
    ) -> RuntimePlanningSnapshot:

        revision = manager.revision

        start_pose = manager.start_pose
        target = manager.target_parking_id
        parking_mode = manager.parking_mode

        # Preserve the base forward configuration.
        configuration = self._configuration

        if parking_mode is ParkingMode.REVERSE:

            configuration = replace(
                self._configuration,

                constraints=replace(
                    self._configuration.constraints,
                    motion_policy=MotionPolicy.FORWARD_REVERSE,
                ),
            )

        elif parking_mode is not ParkingMode.FORWARD:

            raise ValueError(
                "Unsupported runtime parking mode"
            )

        scenario = manager.build_scenario_config()

        context = self.build_map_context(scenario)

        start_state = VehicleState(
            pose=start_pose,
            speed_mps=0.0,
            direction=MovementDirection.STATIONARY,
        )

        mission = MissionRequest(
            request_id=(
                f"runtime_{revision}_{uuid4().hex}"
            ),
            mission_type=MissionType.PARKING,
            target_parking_id=target,
            parking_mode=parking_mode,
        )

        resolved = self._resolver.resolve(
            mission,
            context,
            configuration.vehicle_params,
        )

        if timestamp_ns is None:
            timestamp_ns = time.time_ns()

        request = PlanningRequest.create(
            start_state=start_state,
            resolved_mission=resolved,
            map_context=context,
            configuration=configuration,
            state_received_ns=timestamp_ns,
            created_at_ns=timestamp_ns,
        )

        # Reject unsafe start and goal footprints.
        geometry = CollisionGeometry(request)

        for name, pose in (
            ("START", start_pose),
            ("GOAL", resolved.goal_pose),
        ):
            result = geometry.check_pose(pose)

            if not result.is_valid:
                raise ValueError(
                    f"INVALID_{name}_POSE: "
                    f"obstacles={result.obstacle_ids}, "
                    f"outside_drivable_region="
                    f"{result.outside_drivable_region}"
                )

        # Never return a request for an outdated revision.
        if manager.revision != revision:
            raise RuntimeError(
                "Scenario changed during request construction"
            )

        return RuntimePlanningSnapshot(
            revision=revision,
            request=request,
        )
