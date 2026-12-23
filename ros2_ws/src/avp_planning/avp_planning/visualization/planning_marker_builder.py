"""Render actual planning results, not executable trajectories."""
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from ..adapters.geometry_adapter import yaw_to_quaternion
from avp_planning_core.kinematics.vehicle_footprint import compute_vehicle_footprint


def clear_markers():
    m=Marker(); m.header.frame_id='map'; m.action=Marker.DELETEALL
    return MarkerArray(markers=[m])


def marker(ns,i,kind,color):
    m=Marker(); m.header.frame_id='map'; m.ns=ns; m.id=i
    m.type=kind; m.action=Marker.ADD; m.pose.orientation.w=1.0
    m.color.r,m.color.g,m.color.b,m.color.a=map(float,color)
    return m


def line(ns,i,poses,z,width,color):
    m=marker(ns,i,Marker.LINE_STRIP,color); m.scale.x=width
    m.points=[Point(x=float(p.x),y=float(p.y),z=z) for p in poses]
    return m


def arrow(ns,p,color):
    m=marker(ns,0,Marker.ARROW,color)
    m.pose.position=Point(x=p.x,y=p.y,z=0.35)
    m.pose.orientation=yaw_to_quaternion(p.yaw)
    m.scale.x=1.5; m.scale.y=0.25; m.scale.z=0.25
    return m


def build_planning_markers(request,references,ranked,selected,path):
    out=clear_markers()
    for i,ref in enumerate(references):
        out.markers.append(line('reference_paths',i,ref.poses,0.10,0.09,(0.7,0.7,0.7,1)))
    m=marker('transition_candidates',0,Marker.SPHERE_LIST,(1,0.45,0.05,1))
    m.scale.x=m.scale.y=m.scale.z=0.16
    m.points=[Point(x=t.pose.x,y=t.pose.y,z=0.20) for t in ranked]
    out.markers.append(m)
    out.markers.append(line('road_path',0,[p.pose for p in path.points],0.25,0.16,(0.05,0.55,1,1)))
    out.markers.append(arrow('selected_transition',selected.pose,(1,0.85,0.05,1)))
    goal=request.resolved_mission.goal_pose
    out.markers.append(arrow('parking_goal',goal,(0.1,1,0.25,1)))
    fp=compute_vehicle_footprint(goal,request.configuration.vehicle_params,include_safety_margin=True)
    out.markers.append(line('parking_goal_footprint',0,fp.exterior+(fp.exterior[0],),0.15,0.08,(0.1,1,0.25,1)))
    return out
