"""Integrate manual vehicle state and parking resolution in one ROS node."""
from dataclasses import dataclass
import rclpy
from avp_planning_core.config.loader import load_planning_configuration
from avp_planning_core.config.configuration import PlanningConfiguration
from avp_planning_core.map.lanelet_map_repository import LaneletMapRepository
from avp_planning_core.models.enums import (MissionType, ParkingMode, MotionPolicy, PlanningErrorCode as C, ErrorScope)
from avp_planning_core.models.errors import PlanningError
from avp_planning_core.models.mission import MissionRequest, ResolvedMission
from avp_planning_core.models.vehicle import VehicleState
from avp_planning_core.models.planning_request import PlanningRequest
from avp_planning_core.mission.parking_mission_resolver import ParkingMissionResolver
from avp_planning_core.mission.resolution_error import MissionResolutionError
from .vehicle_visualization_node import VehicleVisualizationNode

@dataclass(frozen=True, slots=True)
class MissionInputs:
    start_state: VehicleState
    resolved_mission: ResolvedMission
    configuration: PlanningConfiguration
    state_received_ns: int


def failure(code, message):
    return MissionResolutionError(PlanningError(code=code, scope=ErrorScope.REQUEST,
        message=message, module_name='mission_node'))


class MissionNode(VehicleVisualizationNode):
    def __init__(self, *, parameter_overrides=None):
        super().__init__(parameter_overrides=parameter_overrides)
        try:
            for name, default in (
                ('config_directory', ''), ('map_path', ''), ('scenario_path', ''),
                ('map_id', 'avp_parking_v1'), ('map_version', '1.0.0'),
                ('request_id', 'mission_001'), ('mission_type', 'PARKING'),
                ('target_parking_id', 'P03'), ('parking_mode', 'FORWARD')):
                self.declare_parameter(name, default)
            self._configuration = load_planning_configuration(self._value('config_directory'))
            if self._configuration.vehicle_params != self._vehicle_params:
                raise failure(C.INVALID_CONFIGURATION, 'Visualization and planning vehicle parameters differ')
            self._repository = LaneletMapRepository(
                self._value('map_path'), self._value('scenario_path'),
                self._configuration.vehicle_params, map_id=self._value('map_id'),
                map_version=self._value('map_version'))
            self._resolver = ParkingMissionResolver()
        except Exception:
            self.destroy_node()
            raise

    def _value(self, name):
        return self.get_parameter(name).value

    def resolve_current_mission(self) -> MissionInputs:
        """Capture fresh state on each explicit call; never cache a result."""
        try:
            kind = MissionType[self._value('mission_type')]
            mode = ParkingMode[self._value('parking_mode')]
        except (KeyError, TypeError) as exc:
            raise failure(C.INVALID_REQUEST, 'Invalid mission type or parking mode') from exc
        if kind is not MissionType.PARKING:
            raise failure(C.UNSUPPORTED_POLICY, 'Only parking missions are supported')
        try:
            mission = MissionRequest(request_id=self._value('request_id'),
                mission_type=kind, target_parking_id=self._value('target_parking_id'),
                parking_mode=mode)
        except (TypeError, ValueError) as exc:
            raise failure(C.INVALID_REQUEST, str(exc)) from exc
        snapshot = self.get_snapshot()
        if snapshot is None:
            raise failure(C.INVALID_START_POSE, 'Vehicle state unavailable')
        constraints = self._configuration.constraints
        if abs(snapshot.state.speed_mps) > constraints.max_start_speed_mps:
            raise failure(C.INVALID_START_SPEED, 'Start speed exceeds configured limit')
        if mode is not ParkingMode.FORWARD or constraints.motion_policy is not MotionPolicy.FORWARD_ONLY:
            raise failure(C.UNSUPPORTED_POLICY, 'PP03 runtime requires forward parking and FORWARD_ONLY')
        resolved = self._resolver.resolve(mission, self._repository.get_map_context(),
                                          self._configuration.vehicle_params)
        return MissionInputs(snapshot.state, resolved, self._configuration, snapshot.received_ns)


    def create_planning_request(self) -> PlanningRequest:
        """Construct a request from a newly resolved mission.

        No planning algorithm is executed by this method.
        The original state snapshot timestamp is preserved.
        """

        inputs = self.resolve_current_mission()

        map_context = self._repository.get_map_context()

        created_at_ns = self.get_clock().now().nanoseconds

        try:
            return PlanningRequest.create(
                start_state=inputs.start_state,
                resolved_mission=inputs.resolved_mission,
                map_context=map_context,
                configuration=inputs.configuration,
                state_received_ns=inputs.state_received_ns,
                created_at_ns=created_at_ns,
            )

        except (TypeError, ValueError) as exc:
            raise failure(
                C.INVALID_REQUEST,
                str(exc),
            ) from exc



def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MissionNode()
        try:
            result = node.resolve_current_mission()
            node.get_logger().info(f'Mission resolved: {result.resolved_mission}; start={result.start_state}')
        except MissionResolutionError as exc:
            node.get_logger().warning(f'Mission rejected: {exc.error.code.name}: {exc}')
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
