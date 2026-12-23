"""LM-R03: real map and isolated geometric matching cases."""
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
from avp_planning_core.global_planner.start_lanelet_matcher import StartLaneletMatcher

@pytest.fixture(scope='module')
def environment():
    root = Path.home() / 'Automated-Valet-Parking'
    cfg = load_planning_configuration(root/'ros2_ws/src/avp_planning/config')
    m = root/'simulation/maps/avp_parking_v1'
    repo = LaneletMapRepository(m/'avp_parking_v1.osm', m/'scenarios/default.yaml', cfg.vehicle_params, map_id='avp_parking_v1', map_version='1.0.0')
    ctx = repo.get_map_context()
    mission = MissionRequest(request_id='lm-test', mission_type=MissionType.PARKING, target_parking_id='P03', parking_mode=ParkingMode.FORWARD)
    resolved = ParkingMissionResolver().resolve(mission, ctx, cfg.vehicle_params)
    req = PlanningRequest.create(start_state=VehicleState(pose=Pose2D(4,8,0), speed_mps=0, direction=MovementDirection.STATIONARY), resolved_mission=resolved, map_context=ctx, configuration=cfg, state_received_ns=0, created_at_ns=0)
    return req, repo

def at(req, x, y, yaw):
    return replace(req, start_state=replace(req.start_state, pose=Pose2D(x,y,yaw)))

@pytest.mark.parametrize('x,y,yaw,expected', [(4,8,0,101),(11,8,0,102),(17,8,0,103),(23,8,0,104),(30,8,0,105),(4,12,math.pi,201),(11,12,math.pi,202),(17,12,math.pi,203),(23,12,math.pi,204),(30,12,math.pi,205),(4,9,0,101),(4,8,math.radians(20),101),(4,8,math.pi,None),(4,8,math.pi/2,None),(-10,8,0,None)])
def test_real_map(environment,x,y,yaw,expected):
    req,repo=environment
    result=StartLaneletMatcher().match(at(req,x,y,yaw),repo)
    assert (None if result is None else result.lanelet_id)==expected

def test_real_projection(environment):
    req,repo=environment
    r=StartLaneletMatcher().match(at(req,4,9,math.radians(20)),repo)
    assert r.lanelet_id==101
    assert (r.projected_pose.x,r.projected_pose.y,r.projected_pose.yaw,r.distance_m,r.heading_error_rad,r.longitudinal_s_m)==pytest.approx((4,8,0,1,math.radians(20),4),abs=1e-5)
    with pytest.raises(FrozenInstanceError):
        r.lanelet_id=102

def synthetic(environment, points):
    req,_=environment
    layer={i:NS(centerline=[NS(x=x,y=y) for x,y in points.get(i,[(100,100),(101,100)])]) for i in req.map_context.lanelet_ids}
    return req,NS(get_map_context=lambda:req.map_context,get_lanelet_map=lambda:NS(laneletLayer=layer))

def test_exact_thresholds(environment):
    req,repo=synthetic(environment,{101:[(0,0),(8,0)]})
    matcher=StartLaneletMatcher()
    assert matcher.match(at(req,4,2,math.pi/4),repo).lanelet_id==101
    assert matcher.match(at(req,4,2.00001,0),repo) is None
    assert matcher.match(at(req,4,0,math.pi/4+1e-5),repo) is None
    assert StartLaneletMatcher(max_distance_m=0.5).match(at(req,4,1,0),repo) is None

def test_tie_and_repeatability(environment):
    req,repo=synthetic(environment,{101:[(0,0),(8,0)],102:[(0,0),(8,0)]})
    matcher=StartLaneletMatcher()
    req=at(req,4,0,0)
    a=matcher.match(req,repo)
    assert a.lanelet_id==101
    assert matcher.match(req,repo)==a

def test_multisegment_projection(environment):
    req,repo=synthetic(environment,{101:[(0,0),(0,0),(4,0),(4,4)]})
    r=StartLaneletMatcher().match(at(req,4,2,math.pi/2),repo)
    assert r.lanelet_id==101
    assert r.longitudinal_s_m==pytest.approx(6)
    assert r.distance_m==pytest.approx(0)

def test_endpoint_clamping(environment):
    req,repo=synthetic(environment,{101:[(0,0),(8,0)]})
    r=StartLaneletMatcher().match(at(req,9,0,0),repo)
    assert (r.projected_pose.x,r.longitudinal_s_m,r.distance_m)==pytest.approx((8,8,1))

@pytest.mark.parametrize('points', [[(0,0)],[(0,0),(0,0)],[(0,0),(math.nan,1)]])
def test_invalid_centerline(environment,points):
    req,repo=synthetic(environment,{101:points})
    with pytest.raises(ValueError,match='centerline'):
        StartLaneletMatcher().match(req,repo)

def test_context_mismatch(environment):
    req,repo=environment
    other=NS(get_map_context=lambda:replace(req.map_context,scenario_id='other'))
    with pytest.raises(ValueError,match='MapContext mismatch'):
        StartLaneletMatcher().match(req,other)

@pytest.mark.parametrize('kwargs,exc', [({'max_distance_m':-1},ValueError),({'max_distance_m':math.inf},ValueError),({'max_heading_error_rad':math.pi+0.1},ValueError),({'max_distance_m':True},TypeError)])
def test_invalid_threshold(kwargs,exc):
    with pytest.raises(exc):
        StartLaneletMatcher(**kwargs)
