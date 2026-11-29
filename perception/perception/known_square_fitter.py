"""Optional sensor-only fitted-square publisher for the supplied simulation."""
import json,math,time
from collections import deque
import numpy as np
from scipy.spatial import cKDTree
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import QoSProfile,qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor,FloatingPointRange,IntegerRange
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from f110_msgs.msg import ObstacleArray,WpntArray
from tf2_ros import Buffer,TransformListener,TransformException
from frenet_conversion.frenet_converter import FrenetConverter
from frenet_conversion.square_fit import fit_visible_square
from frenet_conversion.fitted_shapes import TemporalShapeGate,roi_regions,shape_packet,_contains
from frenet_conversion.shape_rays import confirm_visible_square,confirm_prior_square


# KnownSquareFitter 클래스는 이석규 담당
class KnownSquareFitter(Node):
    # __init__ 함수는 이석규 담당
    def __init__(self):
        super().__init__('known_square_fitter')
        for name,default,lo,hi in [('known_square_side',.30,.01,1.),('pose_error_bound_m',.005,0.,.02),('fit_rate_hz',10.,1.,20.)]:
            self.declare_parameter(name,default,ParameterDescriptor(read_only=True,
                floating_point_range=[FloatingPointRange(from_value=lo,to_value=hi,step=0.)]))
        self.declare_parameter('max_fits_per_cycle',2,ParameterDescriptor(read_only=True,
            integer_range=[IntegerRange(from_value=1,to_value=4,step=1)]))
        self.side=float(self.get_parameter('known_square_side').value)
        self.pose_error=float(self.get_parameter('pose_error_bound_m').value)
        self.max_fits=int(self.get_parameter('max_fits_per_cycle').value)
        self._gate=TemporalShapeGate(self.side);self._scans=deque(maxlen=8)
        self._converter=None;self._length=None;self._tracks=None
        self._last_scan_stamp=-1;self._cursor=0;self._invalidated=set()
        self._tf_buffer=Buffer(cache_time=Duration(seconds=5.))
        self._tf_listener=TransformListener(self._tf_buffer,self)
        self.create_subscription(LaserScan,'/scan',self._scans.append,qos_profile_sensor_data)
        self.create_subscription(ObstacleArray,'/perception/obstacles',self._tracks_cb,QoSProfile(depth=1))
        self.create_subscription(WpntArray,'/global_waypoints_scaled',self._road_cb,10)
        self._publisher=self.create_publisher(String,'/perception/fitted_static_shapes',QoSProfile(depth=1))
        self._timer=self.create_timer(1./float(self.get_parameter('fit_rate_hz').value),self._tick)

    # _tracks_cb 함수는 이석규 담당
    def _tracks_cb(self,message):
        self._tracks=message

    # _road_cb 함수는 이석규 담당
    def _road_cb(self,message):
        if self._converter is not None or len(message.wpnts)<4:return
        points=message.wpnts
        if not np.isfinite([w.s_m for w in points]).all() or points[-1].s_m<=0:return
        self._converter=FrenetConverter(np.array([w.x_m for w in points]),np.array([w.y_m for w in points]),
                                        np.array([w.psi_rad for w in points]))
        self._length=float(points[-1].s_m)
        self._scan_index=cKDTree(np.column_stack([self._converter.waypoints_x,self._converter.waypoints_y]))

    # _project_scan 함수는 이석규 담당
    def _project_scan(self,points):
        """Exact nearest-waypoint seed, without two dense scan-by-map matrices."""
        distances,indices=self._scan_index.query(points,k=2,eps=0.)
        closest=indices[:,0].copy()
        # Preserve numpy.argmin's lowest-index rule for duplicate/equidistant
        # waypoints, using the original norm expression for near ties.
        tolerance=1e-12*np.maximum(1.,distances[:,0])
        road=self._scan_index.data
        for j in np.flatnonzero(distances[:,1]-distances[:,0]<=tolerance):
            ids=sorted(self._scan_index.query_ball_point(points[j],distances[j,0]+tolerance[j]))
            delta=road[ids]-points[j]
            closest[j]=ids[int(np.argmin(np.linalg.norm([delta[:,0],delta[:,1]],axis=0)))]
        self._converter.closest_index=closest
        seed=closest.astype(float)*self._converter.waypoints_distance_m
        return np.array(self._converter.get_frenet_coord(points[:,0],points[:,1],seed))

    # _stamp 함수는 이석규 담당
    @staticmethod
    def _stamp(message):
        return int(message.header.stamp.sec)*10**9+int(message.header.stamp.nanosec)

    # _scan_evidence 함수는 이석규 담당
    def _scan_evidence(self,now_ns):
        for scan in reversed(self._scans):
            if not 0<=now_ns-self._stamp(scan)<=300_000_000 or not scan.header.frame_id:continue
            if (not 8<=len(scan.ranges)<=4096 or scan.angle_increment<=0
                    or not np.isfinite([scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max]).all()):continue
            try:tr=self._tf_buffer.lookup_transform('map',scan.header.frame_id,Time.from_msg(scan.header.stamp))
            except TransformException:continue
            q=tr.transform.rotation;t=tr.transform.translation
            values=np.array([q.x,q.y,q.z,q.w,t.x,t.y])
            if not np.isfinite(values).all() or abs(np.linalg.norm(values[:4])-1.)>.001:continue
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            ranges=np.asarray(scan.ranges,dtype=float)
            valid=np.isfinite(ranges)&(ranges>=scan.range_min)&(ranges<scan.range_max)
            beams=np.flatnonzero(valid)
            angles=scan.angle_min+beams*scan.angle_increment+yaw
            points=np.column_stack([t.x+ranges[valid]*np.cos(angles),t.y+ranges[valid]*np.sin(angles)])
            return scan,(float(t.x),float(t.y),float(yaw)),points,beams
        return None

    # _invalidate 함수는 이석규 담당
    def _invalidate(self,ident):
        self._gate.invalidate(ident);self._invalidated.add(int(ident))

    # _quarantine 함수는 이석규 담당
    def _quarantine(self,ident,keep_fit_history=False):
        self._gate.quarantine(ident,keep_fit_history=keep_fit_history);self._invalidated.add(int(ident))

    # _tick 함수는 이석규 담당
    def _tick(self):
        started=time.perf_counter();now=self.get_clock().now().nanoseconds
        tracks=self._tracks
        tracks_ready=(tracks is not None and tracks.header.frame_id=='map'
                      and 0<=now-self._stamp(tracks)<=300_000_000)
        evidence=self._scan_evidence(now) if tracks_ready and self._converter is not None else None
        ready=evidence is not None;fit_calls=0;attempts=[]
        if tracks_ready:
            current={int(o.id):o for o in tracks.obstacles}
            for ident in set(self._gate.history)|set(self._gate.accepted)|set(self._gate.certificates):
                if ident not in current:
                    # Omission is not contradictory geometry. Retain an
                    # already accepted static shape at its ORIGINAL stamp
                    # and original 2s expiry; partial fits still reset.
                    # Keeping its history also detects a conflicting fit
                    # immediately if the same track reappears.
                    if ident not in self._gate.accepted:self._quarantine(ident)
                elif not current[ident].is_static:self._invalidate(ident)
                elif self._converter is not None:
                    certificate=self._gate.certificates.get(ident) or self._gate.accepted.get(ident)
                    if certificate is not None:
                        try:
                            obs=current[ident];track=self._converter.get_cartesian([obs.s_center],[obs.d_center])[:,0]
                            if not np.isfinite(track).all() or np.linalg.norm(track-certificate['center'])>.35:self._invalidate(ident)
                        except (ValueError,TypeError,IndexError,KeyError,ArithmeticError):self._invalidate(ident)
        elif tracks is not None:
            for ident in set(self._gate.history)|set(self._gate.accepted)|set(self._gate.certificates):self._quarantine(ident)
        if ready:
            scan,sensor,points,beams=evidence;stamp=self._stamp(scan)
            if stamp>self._last_scan_stamp:
                self._last_scan_stamp=stamp
                ss,ds=self._project_scan(points)
                boxes=[dict(id=int(o.id),start=o.s_start,end=o.s_end,right=o.d_right,left=o.d_left) for o in tracks.obstacles]
                rows=roi_regions(ss,ds,beams,boxes,self._length,padding=self.side)
                for row in rows:
                    if not row['unique'] or not current[row['id']].is_static:self._invalidate(row['id'])
                    else:
                        certificate=self._gate.certificates.get(row['id']) or self._gate.accepted.get(row['id'])
                        if certificate is not None and row['indices']:
                            subset=points[row['indices']]
                            if not np.isfinite(subset).all():self._invalidate(row['id'])
                            elif len(subset)<8 or not _contains(np.asarray(certificate['polygon']),subset):
                                self._quarantine(row['id'],keep_fit_history=row['id'] not in self._gate.accepted)
                # Missing returns are occlusion, not contradictory geometry.
                # Only usable current evidence consumes the bounded work slots;
                # zero-point tracks retain private evidence at original expiry.
                eligible=[row for row in rows if row['unique'] and current[row['id']].is_static and len(row['indices'])>=8]
                if eligible:
                    chosen=[eligible[(self._cursor+i)%len(eligible)] for i in range(min(self.max_fits,len(eligible)))]
                    self._cursor=(self._cursor+len(chosen))%len(eligible)
                    for row in chosen:
                        obs=current[row['id']];subset=points[row['indices']]
                        track=self._converter.get_cartesian([obs.s_center],[obs.d_center])[:,0]
                        prior=self._gate.get(row['id'],now)
                        certificate=self._gate.certificates.get(row['id']);prior_rays=None;accepted=None
                        if certificate is not None:
                            prior_rays=confirm_prior_square(certificate['nominal'],sensor,scan.ranges,scan.angle_min,
                                scan.angle_increment,scan.range_min,scan.range_max,row['beams'])
                            accepted=self._gate.confirm(row['id'],stamp,sensor[:2],row['beams'],subset,track,
                                self.get_clock().now().nanoseconds,bool(obs.is_static),row['unique'],self.pose_error,prior_rays)
                        pending=self._gate.confirmation_history.get(row['id'],[])
                        prior_pending=(certificate is not None and row['id'] in self._gate.certificates
                            and prior_rays is not None and pending and pending[-1]['stamp_ns']==stamp)
                        fit=None
                        if accepted is None and not prior_pending and row['unique'] and obs.is_static and len(subset)>=8:
                            fit=fit_visible_square(subset,sensor[:2],self.side);fit_calls+=1
                        rays=(confirm_visible_square(fit.corners,sensor,scan.ranges,scan.angle_min,
                              scan.angle_increment,scan.range_min,scan.range_max,row['beams']) if fit is not None else None)
                        if accepted is None:
                            accepted=self._gate.observe(row['id'],stamp,fit,sensor[:2],row['beams'],track,
                                self.get_clock().now().nanoseconds,bool(obs.is_static),row['unique'],self.pose_error,ray_support=rays)
                        history=self._gate.history.get(row['id'],[])
                        sensors=np.array([item['sensor'] for item in history])
                        span=float(np.max(np.linalg.norm(sensors[:,None,:]-sensors[None,:,:],axis=2))) if len(history)>1 else 0.
                        attempts.append(dict(id=row['id'],points=len(subset),fit_valid=fit is not None,
                            full_visible_rays_confirmed=rays is not None,
                            prior_visible_rays_confirmed=prior_rays is not None,
                            confirmation_support_count=len(self._gate.confirmation_history.get(row['id'],[])),
                            geometry_method=accepted['association']['method'] if accepted is not None else None,
                            face_counts=list(map(int,fit.face_counts)) if fit is not None else None,
                            support_count=len(history),support_span_ms=(history[-1]['stamp_ns']-history[0]['stamp_ns'])/1e6 if history else 0.,
                            viewpoint_span_m=span,accepted=accepted is not None))
                        if prior is not None and accepted is None and row['id'] not in self._gate.accepted:
                            self._invalidated.add(row['id'])
        publication_ns=self.get_clock().now().nanoseconds
        records=self._gate.records(publication_ns)
        # A complete current snapshot revokes omitted geometry without an
        # unbounded event backlog. Legacy pulses are bounded and redundant
        # for the paired authoritative-snapshot consumers.
        packet=json.loads(shape_packet(records,sorted(self._invalidated)[:128],self.side))
        packet['authoritative']=True;packet['snapshot_stamp_ns']=publication_ns
        packet['ready']=ready;packet['fit_calls']=fit_calls;packet['calculation_ms']=(time.perf_counter()-started)*1000
        packet['now_ns']=now;packet['track_age_ms']=(now-self._stamp(tracks))/1e6 if tracks is not None else None
        packet['ready_reason']=('ready' if ready else 'tracks_stale_or_missing' if not tracks_ready
                                else 'map_missing' if self._converter is None else 'scan_or_exact_tf_missing')
        packet['fit_attempts']=attempts
        self._publisher.publish(String(data=json.dumps(packet,allow_nan=False)));self._invalidated.clear()


# main 함수는 이석규 담당
def main(args=None):
    rclpy.init(args=args);node=KnownSquareFitter()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
