#!/usr/bin/env python3
"""RS-R06: replay certified P03 evidence, no planning or production edits."""
from pathlib import Path
from hashlib import sha256
from bisect import bisect_right
import csv,json,math,sys,time,tempfile,subprocess
ROOT=Path.home()/ 'Automated-Valet-Parking'
E=Path.home()/ 'avp_planning_evidence'
CP=E/'geometry_guided_jt4vmx12/geometry_guided_verified.json'
HASH='101f6d78a03482e272fa072a2b968bebfe97e6af7ac6c1a1ec2c6331bf65ff04'
PKG=ROOT/'ros2_ws/src/avp_planning'
CORE=ROOT/'ros2_ws/src/avp_planning_core'
MAP=ROOT/'simulation/maps/avp_parking_v1'
RVIZ=ROOT/'ros2_ws/src/avp_rviz_plugins/rviz/vehicle_state.rviz'
def digest(p): return sha256(p.read_bytes()).hexdigest()
def require(ok,msg):
    if not ok: raise RuntimeError(msg)
def main():
    require(Path.cwd().resolve()==ROOT.resolve(),'Run from project root')
    require(digest(CP)==HASH,'Checkpoint mismatch')
    data=json.loads(CP.read_bytes()); protected=data['preserved_fingerprints']
    for p,h in protected.items(): require(digest(Path(p))==h,'Fingerprint mismatch: '+p)
    print('RS-R06 protected fingerprints:',len(protected),'MATCH',flush=True)
    s=data['selected']; require(data['p03_status']=='CERTIFIED_FORWARD_MISSION_PATH' and s['continuous_full_path_certified'] is True and s['parking_footprint_contained'] is True,'Uncertified evidence')
    sys.path[:0]=[str(CORE),str(PKG)]
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from geometry_msgs.msg import Point,TransformStamped
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from visualization_msgs.msg import Marker,MarkerArray
    from tf2_ros import TransformBroadcaster
    from avp_planning_core.config.loader import load_planning_configuration
    from avp_planning_core.kinematics.kinematic_bicycle import KinematicBicycle
    from avp_planning_core.models.geometry import Pose2D
    from avp_planning_core.models.vehicle import VehicleState
    from avp_planning_core.models.enums import MovementDirection
    from avp_planning.nodes.map_visualization_node import MapVisualizationNode
    from avp_planning.visualization.vehicle_marker_builder import build_vehicle_markers
    from avp_planning.adapters.geometry_adapter import yaw_to_quaternion
    cfg=load_planning_configuration(PKG/'config'); bicycle=KinematicBicycle(cfg.vehicle_params)
    def read(key,name):
        meta=s[key]; p=CP.parent/name
        require(Path(meta['path'])==p and digest(p)==meta['sha256'],'CSV mismatch: '+name)
        with p.open(newline='') as f:
            rows=[(Pose2D(float(r['x']),float(r['y']),float(r['yaw'])),r['direction'],float(r['curvature']),float(r['accumulated_distance_m'])) for r in csv.DictReader(f)]
        require(len(rows)==meta['points'] and len(rows)>=2,'Point count mismatch')
        require(rows[0][3]==0 and rows[-1][1]=='STATIONARY' and rows[-1][2]==0,'Path boundary mismatch')
        require(math.isclose(rows[-1][3],meta['length_m'],abs_tol=1e-8),'Length mismatch')
        for a,b in zip(rows,rows[1:]):
            require(a[1]=='FORWARD' and math.isfinite(a[2]) and math.isfinite(b[3]) and b[3]>a[3],'Invalid forward segment')
            delta=math.atan(cfg.vehicle_params.wheel_base*a[2]); delta=max(-cfg.vehicle_params.max_steer_angle,min(cfg.vehicle_params.max_steer_angle,delta))
            end=bicycle.propagate(a[0],b[3]-a[3],delta)
            require(math.hypot(end.x-b[0].x,end.y-b[0].y)<=1e-6 and abs(math.remainder(end.yaw-b[0].yaw,math.tau))<=1e-6,'Arc reconstruction mismatch')
        print('MATCH:',name,len(rows),'points',flush=True); return rows
    road=read('road','road_path.csv'); parking=read('parking','parking_path.csv'); full=read('full_path','full_path.csv')
    require(road[-1][0]==parking[0][0] and full[0][0]==road[0][0] and full[-1][0]==parking[-1][0],'Path seam mismatch')
    require(math.isclose(full[-1][3],road[-1][3]+parking[-1][3],abs_tol=1e-8),'Merged length mismatch')
    goal=Pose2D(*data['goal']); final=full[-1][0]; pe=math.hypot(final.x-goal.x,final.y-goal.y); ye=abs(math.remainder(final.yaw-goal.yaw,math.tau))
    require(pe<=cfg.constraints.goal_position_tolerance_m and ye<=cfg.constraints.goal_yaw_tolerance_rad,'Goal tolerance exceeded')
    out=Path(tempfile.mkdtemp(prefix='rs_r06_1_panel_',dir=E)); print('Evidence:',out,flush=True)
    report={'step':'RS-R06.1','status':'INCOMPLETE','source_checkpoint_sha256':HASH,'source_csv_sha256':{k:s[k]['sha256'] for k in ('road','parking','full_path')},'goal_error_m':pe,'goal_yaw_error_rad':ye,'final_pose':[final.x,final.y,final.yaw],'length_m':full[-1][3],'visual_confirmation':'PENDING_USER_REVIEW','planning_reexecuted':False,'production_modified':False,'workspace_rebuilt':False,'scope':'Certified static-scene evidence replay; not a controller'}
    def pose_at(rows,ds,d):
        if d>=ds[-1]: return rows[-1][0]
        i=min(len(ds)-2,bisect_right(ds,max(0.,d))-1); a=rows[i]
        delta=math.atan(cfg.vehicle_params.wheel_base*a[2]); delta=max(-cfg.vehicle_params.max_steer_angle,min(cfg.vehicle_params.max_steer_angle,delta))
        return bicycle.propagate(a[0],max(0.,d-ds[i]),delta)
    def marker(i,kind,color):
        m=Marker(); m.header.frame_id='map'; m.ns='road_path'; m.id=i; m.type=kind; m.action=Marker.ADD; m.pose.orientation.w=1.; m.color.r,m.color.g,m.color.b=color; m.color.a=1.; return m
    def line(i,rows,color):
        m=marker(i,Marker.LINE_STRIP,color); m.scale.x=.12; ds=[r[3] for r in rows]; n=max(1,math.ceil(ds[-1]/.05))
        for k in range(n+1):
            p=pose_at(rows,ds,k*ds[-1]/n); m.points.append(Point(x=p.x,y=p.y,z=.45))
        return m
    def arrow(i,p,color):
        m=marker(i,Marker.ARROW,color); m.pose.position.x=p.x; m.pose.position.y=p.y; m.pose.position.z=.55; m.pose.orientation=yaw_to_quaternion(p.yaw); m.scale.x=.9; m.scale.y=.18; m.scale.z=.18; return m
    def write_report():
        p=out/'rs_r06_1_panel_verified.json'
        if not p.exists():
            for name,h in protected.items(): require(digest(Path(name))==h,'Protected input changed: '+name)
            with p.open('x') as f: json.dump(report,f,indent=2)
            print('Checkpoint:',p,'\nSHA256:',digest(p),flush=True)
    class Replay(Node):
        def __init__(self):
            super().__init__('avp_p03_certified_replay'); qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.path_pub=self.create_publisher(MarkerArray,'/avp/planning/path_markers',qos); self.vehicle_pub=self.create_publisher(MarkerArray,'/avp/planning/vehicle_markers',qos); self.tf=TransformBroadcaster(self)
            self.telemetry = self.create_publisher(
                String,
                '/avp/planning/vehicle_telemetry',
                qos
            )

            self.epoch = None
            self.phase = None

            self.paused_elapsed = 0.0
            self.mode = 'AUTO_WAIT'
            self.wait_seconds = 3.0

            self.run_id = 1
            self.completed_runs = set()

            self.ds = [r[3] for r in full]

            self.static = [
                line(700, road, (.1, 1., .2)),
                line(701, parking, (.1, .5, 1.)),
                arrow(702, road[-1][0], (1., .5, .05)),
                arrow(703, goal, (.1, 1., .2))
            ]

            self.start_srv = self.create_service(
                Trigger,
                '/avp/playback/start',
                self.on_start
            )

            self.pause_srv = self.create_service(
                Trigger,
                '/avp/playback/pause',
                self.on_pause
            )

            self.reset_srv = self.create_service(
                Trigger,
                '/avp/playback/reset',
                self.on_reset
            )

            self.replay_srv = self.create_service(
                Trigger,
                '/avp/playback/replay',
                self.on_replay
            )

            self.create_timer(.1, self.tick)
        def tick(self):
            now = time.monotonic()
            length = self.ds[-1]

            if self.mode == 'AUTO_WAIT':
                if self.epoch is None:
                    if (
                        self.path_pub.get_subscription_count()
                        and self.vehicle_pub.get_subscription_count()
                    ):
                        self.epoch = now + self.wait_seconds

                if (
                    self.epoch is not None
                    and now >= self.epoch
                ):
                    self.mode = 'RUNNING'

            if self.mode == 'RUNNING':
                elapsed = max(0.0, now - self.epoch)

                if elapsed >= length:
                    elapsed = length
                    self.mode = 'COMPLETE'

            elif self.mode == 'PAUSED':
                elapsed = self.paused_elapsed

            elif self.mode == 'COMPLETE':
                elapsed = length

            else:
                elapsed = 0.0

            moving = self.mode == 'RUNNING'

            phase = (
                'WAITING'
                if self.mode == 'AUTO_WAIT'
                else self.mode
            )
            p=pose_at(full,self.ds,min(length,max(0.,elapsed))); state=VehicleState(pose=p,speed_mps=1. if moving else 0.,direction=MovementDirection.FORWARD if moving else MovementDirection.STATIONARY)
            stamp=self.get_clock().now().to_msg(); tf=TransformStamped(); tf.header.frame_id='map'; tf.header.stamp=stamp; tf.child_frame_id='base_link'; tf.transform.translation.x=p.x; tf.transform.translation.y=p.y; tf.transform.rotation=yaw_to_quaternion(p.yaw); self.tf.sendTransform(tf); self.vehicle_pub.publish(build_vehicle_markers(state,cfg.vehicle_params,stamp))
            d=min(length,max(0.,elapsed)); i=min(len(self.ds)-2,max(0,bisect_right(self.ds,d)-1)); k=full[i][2] if moving else 0.
            delta=math.atan(cfg.vehicle_params.wheel_base*k)
            values=[f'{p.x:.3f} m',f'{p.y:.3f} m',f'{math.degrees(p.yaw):.2f} deg',f'{state.speed_mps:.2f} m/s',f'{math.degrees(delta):.2f} deg',f'{k:.4f} 1/m',state.direction.name,f'{length:.3f} m',f'{d:.3f} m',f'{length-d:.3f} m',f'{100*d/length:.1f}%', 'P03','CERTIFIED',phase,f'{math.hypot(p.x-goal.x,p.y-goal.y):.3f} m',f'{math.degrees(abs(math.remainder(p.yaw-goal.yaw,math.tau))):.2f} deg']
            msg=String(); msg.data=json.dumps(values); self.telemetry.publish(msg)
            if phase!=self.phase:
                self.phase=phase; label=marker(704,Marker.TEXT_VIEW_FACING,(.1,1.,.2)); label.pose.position.x=17.; label.pose.position.y=21.; label.pose.position.z=.7; label.scale.z=.45; label.text='P03 | CERTIFIED FORWARD PATH | '+phase; self.path_pub.publish(MarkerArray(markers=self.static+[label])); print('RS-R06 PLAYBACK',phase,flush=True)
                if phase == 'COMPLETE':
                    report['status'] = (
                        'CERTIFIED_PATH_REPLAY_COMPLETE'
                    )
                    report['final_speed_mps'] = 0.0

                    position_error = math.hypot(
                        p.x - goal.x,
                        p.y - goal.y
                    )

                    yaw_error = abs(
                        math.remainder(
                            p.yaw - goal.yaw,
                            math.tau
                        )
                    )

                    print(
                        'Final pose:', p,
                        'goal error:', position_error,
                        'm;', math.degrees(yaw_error),
                        'deg',
                        flush=True
                    )

                    if self.run_id not in self.completed_runs:
                        for name, h in protected.items():
                            require(
                                digest(Path(name)) == h,
                                'Protected input changed: ' + name
                            )

                        for key, name in (
                            ('road', 'road_path.csv'),
                            ('parking', 'parking_path.csv'),
                            ('full_path', 'full_path.csv')
                        ):
                            require(
                                digest(CP.parent / name)
                                == s[key]['sha256'],
                                'CSV changed: ' + name
                            )

                        run_report = {
                            **report,
                            'run_id': self.run_id,
                            'final_pose': [
                                p.x, p.y, p.yaw
                            ],
                            'goal_error_m': position_error,
                            'goal_yaw_error_rad': yaw_error,
                            'protected_fingerprints_matched':
                                len(protected),
                            'playback_status': 'COMPLETE'
                        }

                        run_path = out / (
                            f'playback_run_{self.run_id:03d}.json'
                        )

                        with run_path.open('x') as f:
                            json.dump(
                                run_report,
                                f,
                                indent=2
                            )

                        self.completed_runs.add(self.run_id)

                        print(
                            'Playback evidence:', run_path,
                            '\nSHA256:', digest(run_path),
                            flush=True
                        )

                    write_report()
        def on_start(self, request, response):
            if self.mode not in ('WAITING', 'PAUSED'):
                response.success = False
                response.message = (
                    f'Start unavailable in {self.mode}'
                )
                return response

            self.epoch = (
                time.monotonic() - self.paused_elapsed
            )
            self.mode = 'RUNNING'

            response.success = True
            response.message = 'Playback started/resumed'
            return response

        def on_pause(self, request, response):
            if self.mode != 'RUNNING':
                response.success = False
                response.message = 'Playback is not running'
                return response

            elapsed = time.monotonic() - self.epoch

            if elapsed >= self.ds[-1]:
                self.tick()
                response.success = False
                response.message = 'Playback already complete'
                return response

            self.paused_elapsed = max(0.0, elapsed)
            self.mode = 'PAUSED'

            response.success = True
            response.message = 'Playback paused'
            return response

        def on_reset(self, request, response):
            self.run_id += 1
            self.epoch = None
            self.paused_elapsed = 0.0
            self.mode = 'WAITING'
            self.phase = None

            response.success = True
            response.message = 'Reset to start pose'
            return response

        def on_replay(self, request, response):
            self.run_id += 1
            self.epoch = None
            self.paused_elapsed = 0.0
            self.mode = 'AUTO_WAIT'
            self.phase = None

            response.success = True
            response.message = 'Replay scheduled'
            return response    
    rclpy.init(args=[]); map_node=demo=executor=rviz=None
    try:
        map_node=MapVisualizationNode(parameter_overrides=[Parameter('map_path',value=str(MAP/'avp_parking_v1.osm')),Parameter('scenario_path',value=str(MAP/'scenarios/default.yaml')),Parameter('vehicle_params_path',value=str(PKG/'config/vehicle_params.yaml'))]); demo=Replay(); executor=SingleThreadedExecutor(); executor.add_node(map_node); executor.add_node(demo)
        with (out/'rviz_output.log').open('x') as log:
            rviz=subprocess.Popen(['rviz2','-d',str(RVIZ)],stdout=log,stderr=subprocess.STDOUT)
            while rclpy.ok() and rviz.poll() is None: executor.spin_once(timeout_sec=.1)
            if rviz.poll() not in (None,0): raise RuntimeError('RViz exited; see rviz_output.log')
    except KeyboardInterrupt: pass
    finally:
        if rviz is not None and rviz.poll() is None:
            rviz.terminate()
            try: rviz.wait(timeout=5)
            except subprocess.TimeoutExpired: rviz.kill(); rviz.wait()
        if executor is not None: executor.shutdown()
        for node in (demo,map_node):
            if node is not None: node.destroy_node()
        rclpy.try_shutdown(); write_report()
    print('RS-R06:',report['status'],'| visual review required | no planning / build / pytest',flush=True)
if __name__=='__main__': main()
