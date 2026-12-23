"""PP04 PlanningRequest and MissionInputs binding: focused persistent tests."""
from dataclasses import FrozenInstanceError, replace
from hashlib import sha256
from pathlib import Path
import math

import pytest
import rclpy
from rclpy.parameter import Parameter

from avp_planning.nodes.mission_node import MissionNode
from avp_planning_core.config.fingerprint import planning_config_sha256
from avp_planning_core.mission.resolution_error import MissionResolutionError
from avp_planning_core.models.enums import ErrorScope, PlanningErrorCode as C
from avp_planning_core.models.geometry import Pose2D
from avp_planning_core.models.planning_request import PlanningRequest, RequestContext

ROOT = Path.home() / "Automated-Valet-Parking"
CONFIG = ROOT / "ros2_ws/src/avp_planning/config"
MAP = ROOT / "simulation/maps/avp_parking_v1/avp_parking_v1.osm"
SCENARIO = MAP.parent / "scenarios/default.yaml"


@pytest.fixture(scope="module")
def mission_node():
    params = {
        "config_directory": str(CONFIG),
        "vehicle_params_path": str(CONFIG / "vehicle_params.yaml"),
        "map_path": str(MAP),
        "scenario_path": str(SCENARIO),
    }
    rclpy.init()
    node = None
    try:
        node = MissionNode(parameter_overrides=[
            Parameter(key, value=value) for key, value in params.items()
        ])
        yield node
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


@pytest.fixture(scope="module")
def planning_request(mission_node):
    return mission_node.create_planning_request()


def test_default_planning_request(planning_request):
    q = planning_request
    assert type(q) is PlanningRequest
    assert type(q.context) is RequestContext
    assert q.start_state.pose == Pose2D(4.0, 8.0, 0.0)
    assert q.start_state.speed_mps == 0
    assert q.context.request_id == q.resolved_mission.mission.request_id == "mission_001"
    goal = q.resolved_mission
    assert goal.mission.target_parking_id == "P03"
    assert goal.approach_lanelet_ids == (102, 103, 203, 204)
    assert goal.allowed_parking_ids == ("P03",)
    for actual, expected in zip(
        (goal.goal_pose.x, goal.goal_pose.y, goal.goal_pose.yaw),
        (15.5, 15.655, math.pi / 2),
    ):
        assert math.isclose(actual, expected, rel_tol=0, abs_tol=1e-5)


def test_actual_environment_fingerprints(planning_request):
    q = planning_request
    assert q.context.map_sha256 == q.map_context.metadata.map_sha256 == sha256(MAP.read_bytes()).hexdigest()
    assert q.context.scenario_sha256 == q.map_context.scenario_sha256 == sha256(SCENARIO.read_bytes()).hexdigest()
    assert q.context.config_sha256 == planning_config_sha256(q.configuration)
    assert q.context.config_sha256 == "7ca6a6a5b3319a6f57c799d00b5bbd00d3701cbf05edb294f7bb8623eba94e1d"


def test_snapshot_and_repository_binding(mission_node, planning_request):
    q = planning_request
    snapshot = mission_node.get_snapshot()
    assert q.start_state == snapshot.state
    assert q.state_received_ns == snapshot.received_ns
    assert q.map_context is mission_node._repository.get_map_context()
    assert q.configuration is mission_node._configuration
    assert type(q.context.created_at_ns) is int and q.context.created_at_ns >= 0


def test_factory_and_immutability(planning_request):
    q = planning_request
    reconstructed = PlanningRequest.create(
        start_state=q.start_state, resolved_mission=q.resolved_mission,
        map_context=q.map_context, configuration=q.configuration,
        state_received_ns=q.state_received_ns, created_at_ns=q.context.created_at_ns,
    )
    assert reconstructed == q
    with pytest.raises(FrozenInstanceError):
        q.state_received_ns = 0
    with pytest.raises(FrozenInstanceError):
        q.context.request_id = "other"


def test_request_identity_mismatch(planning_request):
    q = planning_request
    with pytest.raises(ValueError, match="Mission request ID mismatch"):
        replace(q, context=replace(q.context, request_id="other_request"))


@pytest.mark.parametrize("field, message", [
    ("map_sha256", "Map fingerprint mismatch"),
    ("scenario_sha256", "Scenario fingerprint mismatch"),
    ("config_sha256", "Configuration fingerprint mismatch"),
])
def test_fingerprint_mismatch(planning_request, field, message):
    q = planning_request
    observed = getattr(q.context, field)
    other = "0" * 64 if observed != "0" * 64 else "1" * 64
    with pytest.raises(ValueError, match=message):
        replace(q, context=replace(q.context, **{field: other}))


def test_configuration_change_cannot_reuse_old_identity(planning_request):
    q = planning_request
    constraints = replace(
        q.configuration.constraints,
        max_start_speed_mps=q.configuration.constraints.max_start_speed_mps + 0.01,
    )
    different = replace(q.configuration, constraints=constraints)
    assert planning_config_sha256(different) != q.context.config_sha256
    with pytest.raises(ValueError, match="Configuration fingerprint mismatch"):
        replace(q, configuration=different)


@pytest.mark.parametrize("field", [
    "context", "start_state", "resolved_mission", "map_context", "configuration",
    "state_received_ns",
])
def test_reject_invalid_field_type(planning_request, field):
    with pytest.raises(TypeError):
        replace(planning_request, **{field: None})


def test_reject_invalid_snapshot_timestamp(planning_request):
    with pytest.raises(TypeError):
        replace(planning_request, state_received_ns=True)
    with pytest.raises(ValueError, match="non-negative"):
        replace(planning_request, state_received_ns=-1)


def test_unknown_approach_lanelet(planning_request):
    q = planning_request
    unknown = max(q.map_context.lanelet_ids) + 1
    mission = replace(q.resolved_mission, approach_lanelet_ids=(unknown,))
    with pytest.raises(ValueError, match="Unknown approach lanelet ID"):
        replace(q, resolved_mission=mission)


def test_unknown_allowed_parking(planning_request):
    q = planning_request
    unknown = "PP04_UNKNOWN_PARKING"
    assert unknown not in {a.parking_id for a in q.map_context.parking_areas}
    mission = replace(
        q.resolved_mission,
        allowed_parking_ids=q.resolved_mission.allowed_parking_ids + (unknown,),
    )
    with pytest.raises(ValueError, match="Unknown allowed parking ID"):
        replace(q, resolved_mission=mission)


def test_new_request_uses_current_snapshot(mission_node, planning_request):
    original = mission_node.get_snapshot()
    q = planning_request
    # Synthetic state injection, as in PP03: no repeated ROS transport test.
    updated = replace(original.state, pose=Pose2D(5.0, 8.0, 0.0))
    try:
        mission_node._commit(updated, None)
        fresh = mission_node.create_planning_request()
        snapshot = mission_node.get_snapshot()
        assert fresh is not q
        assert fresh.start_state == snapshot.state
        assert fresh.start_state.pose == updated.pose
        assert fresh.state_received_ns == snapshot.received_ns
        assert q.start_state.pose == Pose2D(4.0, 8.0, 0.0)
        assert fresh.resolved_mission == q.resolved_mission
    finally:
        mission_node._commit(original.state, None)


def test_occupied_mission_error_propagation(mission_node):
    original = mission_node.get_parameter("target_parking_id").value
    try:
        result = mission_node.set_parameters([Parameter("target_parking_id", value="P02")])
        assert result[0].successful
        with pytest.raises(MissionResolutionError) as exc:
            mission_node.create_planning_request()
        assert exc.value.error.code is C.PARKING_OCCUPIED
        assert exc.value.error.scope is ErrorScope.REQUEST
    finally:
        result = mission_node.set_parameters([Parameter("target_parking_id", value=original)])
        assert result[0].successful


def test_uninitialized_state_error_propagation(mission_node):
    original = mission_node.get_snapshot()
    try:
        mission_node.reset_state()
        with pytest.raises(MissionResolutionError) as exc:
            mission_node.create_planning_request()
        assert exc.value.error.code is C.INVALID_START_POSE
        assert exc.value.error.scope is ErrorScope.REQUEST
    finally:
        mission_node._commit(original.state, None)
