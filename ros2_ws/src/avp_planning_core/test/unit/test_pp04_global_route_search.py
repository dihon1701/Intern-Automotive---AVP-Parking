"""GR-R03: native routing and controlled budget/contract cases."""
from dataclasses import replace, FrozenInstanceError
from pathlib import Path
from types import SimpleNamespace as NS
import math
import pytest
from avp_planning_core.config.loader import load_planning_configuration
from avp_planning_core.map.lanelet_map_repository import LaneletMapRepository
from avp_planning_core.models.enums import MissionType, ParkingMode, MovementDirection
from avp_planning_core.models.geometry import Pose2D
from avp_planning_core.models.vehicle import VehicleState
from avp_planning_core.models.mission import MissionRequest
from avp_planning_core.models.planning_request import PlanningRequest
from avp_planning_core.mission.parking_mission_resolver import ParkingMissionResolver
from avp_planning_core.global_planner.global_route_search import GlobalRouteSearch
from avp_planning_core.models.enums import ModuleStatus, PlanningErrorCode

@pytest.fixture(scope='module')
def environment():
    root = Path.home() / 'Automated-Valet-Parking'
    cfg = load_planning_configuration(root/'ros2_ws/src/avp_planning/config')
    m = root/'simulation/maps/avp_parking_v1'
    repo = LaneletMapRepository(m/'avp_parking_v1.osm', m/'scenarios/default.yaml', cfg.vehicle_params, map_id='avp_parking_v1', map_version='1.0.0')
    ctx = repo.get_map_context()
    mission = MissionRequest(request_id='gr-test', mission_type=MissionType.PARKING, target_parking_id='P03', parking_mode=ParkingMode.FORWARD)
    resolved = ParkingMissionResolver().resolve(mission, ctx, cfg.vehicle_params)
    req = PlanningRequest.create(start_state=VehicleState(pose=Pose2D(4,8,0), speed_mps=0, direction=MovementDirection.STATIONARY), resolved_mission=resolved, map_context=ctx, configuration=cfg, state_received_ns=0, created_at_ns=0)
    return req, repo

def at(req, x, y, yaw):
    return replace(req, start_state=replace(req.start_state, pose=Pose2D(x,y,yaw)))

class Budget:
    def __init__(self, time=10, iterations=100, cancelled=False):
        self.time, self.iterations, self.cancelled = time, iterations, cancelled
    def remaining_time_sec(self): return self.time
    def remaining_iterations(self): return self.iterations
    def is_cancelled(self): return self.cancelled
    def is_exhausted(self): return self.time <= 0 or self.iterations <= 0
    def consume_iteration(self): raise AssertionError('Routing must not consume iterations')


def approaches(req, ids):
    return replace(req, resolved_mission=replace(req.resolved_mission, approach_lanelet_ids=ids))


@pytest.mark.parametrize('x,y,yaw,ids,paths,unreachable,full,remaining', [
    (4,8,0,(102,103,203,204),((101,102),(101,102,103)),(203,204),(14,20),(10,16)),
    (30,12,math.pi,(102,103,203,204),((205,204),(205,204,203)),(102,103),(14,20),(10,16)),
    (11,8,0,(102,103),((102,),(102,103)),(),(6,12),(3,9)),
    (4,12,math.pi,(201,),((201,),),(),(8,),(4,)),
    (4,8,0,(105,),((101,102,103,104,105),),(),(34,),(30,)),
])
def test_native_routes(environment,x,y,yaw,ids,paths,unreachable,full,remaining):
    req,repo=environment
    req=approaches(at(req,x,y,yaw),ids)
    budget=Budget()
    result=GlobalRouteSearch().search(req,repo,budget)
    assert result.status is ModuleStatus.SUCCESS, result.error
    assert result.error is None
    assert tuple(c.route.lanelet_ids for c in result.candidates)==paths
    assert tuple(c.approach_lanelet_id for c in result.candidates)==tuple(p[-1] for p in paths)
    assert result.unreachable_approach_ids==unreachable
    assert tuple(c.route.route_length_m for c in result.candidates)==pytest.approx(full,abs=1e-5)
    assert tuple(c.remaining_length_m for c in result.candidates)==pytest.approx(remaining,abs=1e-5)
    assert budget.iterations==100


@pytest.mark.parametrize('x,y,yaw,ids,code', [
    (4,8,0,(203,204),PlanningErrorCode.GLOBAL_ROUTE_NOT_FOUND),
    (-10,8,0,(102,),PlanningErrorCode.START_LANELET_NOT_FOUND),
    (4,8,0,(),PlanningErrorCode.GOAL_LANELET_NOT_FOUND),
])
def test_failure(environment,x,y,yaw,ids,code):
    req,repo=environment
    r=GlobalRouteSearch().search(approaches(at(req,x,y,yaw),ids),repo,Budget())
    assert r.status is ModuleStatus.FAILURE
    assert r.error.code is code
    assert not r.candidates


@pytest.mark.parametrize('kwargs,status,code', [
    ({'cancelled':True},ModuleStatus.CANCELLED,PlanningErrorCode.REQUEST_CANCELLED),
    ({'time':0},ModuleStatus.TIMED_OUT,PlanningErrorCode.PLANNING_TIMEOUT),
    ({'iterations':0},ModuleStatus.TIMED_OUT,PlanningErrorCode.ITERATION_LIMIT_EXCEEDED),
])
def test_budget(environment,kwargs,status,code):
    req,repo=environment
    r=GlobalRouteSearch().search(req,repo,Budget(**kwargs))
    assert r.status is status and r.error.code is code
    assert r.start_match is None and not r.candidates


def proxy(repo, graph):
    return NS(get_map_context=repo.get_map_context,get_lanelet_map=repo.get_lanelet_map,get_routing_graph=lambda:graph)


@pytest.mark.parametrize('mode', ['endpoints','edge'])
def test_invalid_native_path(environment,mode):
    req,repo=environment
    layer=repo.get_lanelet_map().laneletLayer
    req=approaches(req,(103,))
    graph=NS(shortestPath=lambda *args: [layer[101]] if mode=='endpoints' else [layer[101],layer[103]],following=lambda *args: [layer[102]])
    r=GlobalRouteSearch().search(req,proxy(repo,graph),Budget())
    assert r.status is ModuleStatus.FAILURE
    assert r.error.code is PlanningErrorCode.MODULE_CONTRACT_VIOLATION


@pytest.mark.parametrize('cancel', [True,False])
def test_interrupted_native_call(environment,cancel):
    req,repo=environment
    budget=Budget()
    native=repo.get_routing_graph()
    calls=[]
    def shortest(*args):
        calls.append(args)
        path=native.shortestPath(*args)
        if len(calls)==2:
            if cancel: budget.cancelled=True
            else: budget.time=0
        return path
    graph=NS(shortestPath=shortest,following=native.following)
    r=GlobalRouteSearch().search(req,proxy(repo,graph),budget)
    assert r.status is (ModuleStatus.CANCELLED if cancel else ModuleStatus.TIMED_OUT)
    assert r.error.code is (PlanningErrorCode.REQUEST_CANCELLED if cancel else PlanningErrorCode.PLANNING_TIMEOUT)
    assert len(calls)==2
    assert all(a[2:]==(0,False) for a in calls)
    assert tuple(c.approach_lanelet_id for c in r.candidates)==(102,)


def test_context_mismatch(environment):
    req,repo=environment
    other=NS(get_map_context=lambda:replace(req.map_context,scenario_id='other'))
    r=GlobalRouteSearch().search(req,other,Budget())
    assert r.status is ModuleStatus.FAILURE
    assert r.error.code is PlanningErrorCode.SNAPSHOT_MISMATCH


def test_repeatability_and_immutability(environment):
    req,repo=environment
    before=repr(req)
    context=repo.get_map_context()
    a=GlobalRouteSearch().search(req,repo,Budget())
    b=GlobalRouteSearch().search(approaches(req,tuple(reversed(req.resolved_mission.approach_lanelet_ids))),repo,Budget())
    assert a.status is ModuleStatus.SUCCESS
    assert a==b
    assert repr(req)==before and repo.get_map_context()==context
    with pytest.raises(FrozenInstanceError): a.candidates=()
    with pytest.raises(FrozenInstanceError): a.candidates[0].remaining_length_m=0
