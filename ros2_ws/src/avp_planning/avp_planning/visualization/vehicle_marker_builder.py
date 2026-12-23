"""Vehicle markers in map coordinates, referenced to the rear axle."""
import math
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from avp_planning_core.kinematics.vehicle_footprint import compute_vehicle_footprint
from ..adapters.geometry_adapter import yaw_to_quaternion

NAMESPACES = ("vehicle_body", "vehicle_safety_footprint", "vehicle_heading")

def build_vehicle_markers(state, vehicle_params, stamp):
    pose = state.pose
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    def marker(ns, kind):
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = stamp
        m.ns, m.id, m.type, m.action = ns, 0, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        return m
    body = marker(NAMESPACES[0], Marker.CUBE)
    dx, dy = vehicle_params.body_center_offset_x, vehicle_params.body_center_offset_y
    body.pose.position.x = pose.x + c*dx - s*dy
    body.pose.position.y = pose.y + s*dx + c*dy
    body.pose.position.z = vehicle_params.vehicle_height / 2.0
    body.pose.orientation = yaw_to_quaternion(pose.yaw)
    body.scale.x, body.scale.y, body.scale.z = vehicle_params.length, vehicle_params.width, vehicle_params.vehicle_height
    body.color.r, body.color.g, body.color.b, body.color.a = 0.15, 0.45, 0.95, 0.65
    safety = marker(NAMESPACES[1], Marker.LINE_STRIP)
    safety.scale.x = 0.06
    safety.color.r, safety.color.a = 1.0, 1.0
    ring = compute_vehicle_footprint(pose, vehicle_params, include_safety_margin=True).exterior
    safety.points = [Point(x=p.x, y=p.y, z=0.15) for p in (*ring, ring[0])]
    heading = marker(NAMESPACES[2], Marker.ARROW)
    z = vehicle_params.vehicle_height + 0.1
    heading.points = [Point(x=pose.x, y=pose.y, z=z), Point(x=pose.x+vehicle_params.wheel_base*c, y=pose.y+vehicle_params.wheel_base*s, z=z)]
    heading.scale.x, heading.scale.y, heading.scale.z = 0.12, 0.25, 0.35
    heading.color.g, heading.color.a = 1.0, 1.0
    return MarkerArray(markers=[body, safety, heading])

def delete_vehicle_markers(stamp):
    result = MarkerArray()
    for ns in NAMESPACES:
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = stamp
        m.ns, m.id, m.action = ns, 0, Marker.DELETE
        result.markers.append(m)
    return result
