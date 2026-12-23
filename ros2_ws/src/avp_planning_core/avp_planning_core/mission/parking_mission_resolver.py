"""Resolve parking geometry without ROS or path search."""
from shapely.errors import GEOSException

from ..models.enums import (
    ErrorScope, MissionType, ParkingOccupancy, PlanningErrorCode,
)
from ..models.errors import PlanningError
from ..models.map_context import MapContext
from ..models.mission import MissionRequest, ResolvedMission
from ..models.vehicle import VehicleParameters
from ..map.parking_goal import compute_parking_goal_pose
from ..map.parking_footprint import validate_parking_footprint
from ..map.parking_occupancy import compute_parking_occupancy
from .resolution_error import MissionResolutionError


def _failure(code: PlanningErrorCode, message: str) -> MissionResolutionError:
    return MissionResolutionError(PlanningError(
        code=code, scope=ErrorScope.REQUEST, message=message,
        module_name="parking_mission_resolver",
    ))


class ParkingMissionResolver:
    """Resolve forward or reverse parking goal geometry only."""

    def resolve(self, mission: MissionRequest, map_context: MapContext,
                vehicle_params: VehicleParameters) -> ResolvedMission:
        if type(mission) is not MissionRequest:
            raise _failure(PlanningErrorCode.INVALID_REQUEST,
                           "Expected MissionRequest")
        if type(map_context) is not MapContext:
            raise _failure(PlanningErrorCode.INVALID_MAP,
                           "Expected MapContext")
        if type(vehicle_params) is not VehicleParameters:
            raise _failure(PlanningErrorCode.INVALID_CONFIGURATION,
                           "Expected VehicleParameters")
        if map_context.metadata.frame_id != "map":
            raise _failure(PlanningErrorCode.INVALID_FRAME,
                           "Expected map frame")
        if mission.mission_type is not MissionType.PARKING:
            raise _failure(PlanningErrorCode.UNSUPPORTED_POLICY,
                           "Only parking mission geometry is supported")
        matches = tuple(area for area in map_context.parking_areas
                        if area.parking_id == mission.target_parking_id)
        if not matches:
            raise _failure(PlanningErrorCode.PARKING_NOT_FOUND,
                           f"Parking area not found: {mission.target_parking_id}")
        if len(matches) != 1:
            raise _failure(PlanningErrorCode.INVALID_MAP,
                           "Duplicate target parking ID")
        area = matches[0]
        occupancy = compute_parking_occupancy(area, map_context.static_obstacles)
        if occupancy is ParkingOccupancy.OCCUPIED:
            raise _failure(PlanningErrorCode.PARKING_OCCUPIED,
                           f"Parking area occupied: {area.parking_id}")
        if occupancy is not ParkingOccupancy.FREE:
            raise _failure(PlanningErrorCode.PARKING_OCCUPANCY_UNKNOWN,
                           f"Parking occupancy unknown: {area.parking_id}")
        try:
            goal = compute_parking_goal_pose(area, vehicle_params, mission.parking_mode)
        except (ValueError, TypeError, GEOSException) as exc:
            raise _failure(PlanningErrorCode.INVALID_GOAL_POSE,
                           f"Cannot compute parking goal: {exc}") from exc
        try:
            contained = validate_parking_footprint(area, goal, vehicle_params)
        except (ValueError, TypeError, GEOSException) as exc:
            raise _failure(PlanningErrorCode.INVALID_GOAL_POSE,
                           f"Cannot validate goal footprint: {exc}") from exc
        if not contained:
            raise _failure(PlanningErrorCode.GOAL_OUTSIDE_PARKING,
                           f"Safety footprint outside parking area: {area.parking_id}")
        approach = area.approach_lanelet_ids
        if not approach or not set(approach).issubset(map_context.lanelet_ids):
            raise _failure(PlanningErrorCode.INVALID_MAP,
                           f"Invalid approach lanelets: {area.parking_id}")
        return ResolvedMission(mission=mission, goal_pose=goal,
                               approach_lanelet_ids=approach,
                               allowed_parking_ids=(area.parking_id,))
