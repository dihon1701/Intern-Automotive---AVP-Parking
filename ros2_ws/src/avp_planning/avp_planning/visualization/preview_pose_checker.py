"""Discrete preview only; never certifies continuous motion."""
from shapely.geometry import Polygon
from shapely.ops import unary_union
from avp_planning_core.kinematics.vehicle_footprint import compute_vehicle_footprint
from avp_planning_core.collision.collision_checker import CollisionResult


def polygon(p):
    result = Polygon([(v.x,v.y) for v in p.exterior], [[(v.x,v.y) for v in ring] for ring in p.holes])
    if result.is_empty or not result.is_valid:
        raise ValueError('Invalid preview polygon')
    return result


class PreviewPoseChecker:
    def __init__(self,ctx,resolved,params):
        self.params=params
        self.region=unary_union([polygon(p) for p in ctx.road_region.polygons+ctx.maneuver_region.polygons]+[polygon(a.boundary) for a in ctx.parking_areas if a.parking_id in resolved.allowed_parking_ids])
        self.obstacles=[(o.obstacle_id,polygon(o.boundary)) for o in ctx.static_obstacles]
    def check_pose(self,pose):
        footprint=polygon(compute_vehicle_footprint(pose,self.params,include_safety_margin=True))
        hits=tuple(i for i,p in self.obstacles if p.intersects(footprint))
        outside=not self.region.covers(footprint)
        valid=not hits and not outside
        return CollisionResult(valid,hits,outside,None if valid else pose)
    def check_motion(self,*args,**kwargs):
        raise NotImplementedError('Continuous checking deferred to PP05')
    def check_path(self,*args,**kwargs):
        raise NotImplementedError('Continuous checking deferred to PP05')
