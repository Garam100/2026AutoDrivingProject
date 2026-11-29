import os
import copy
import rclpy
import numpy as np
from builtin_interfaces.msg import Time
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from f110_msgs.msg import WpntArray, OTWpntArray, ObstacleArray
from visualization_msgs.msg import Marker, MarkerArray
try:
    from vesc_msgs.msg import VescStateStamped
except:
    pass

from state_machine.transitions import dummy_transition, timetrials_transition, head_to_head_transition
from state_machine.state_types import StateType
from state_machine.states import DefaultStateLogic
from state_machine.state_machine_params import StateMachineParams
from frenet_conversion.frenet_converter import FrenetConverter
from frenet_conversion.vehicle_footprint import FootprintChecker,declare_vehicle_dimensions,declare_collision_extensions
from frenet_conversion.fitted_shapes import declare_shape_usage


def time_to_float(time_instant: Time):
    return time_instant.sec + time_instant.nanosec * 1e-9


class StateMachine(Node):

    # __init__ 함수 (수정: 이석규)
    def __init__(self):
        super().__init__(
            'state_machine',
            allow_undeclared_parameters=True,
            automatically_declare_parameters_from_overrides=True
        )
        self.vehicle_length,self.vehicle_width=declare_vehicle_dimensions(self)
        self.collision_front_extension_m,self.collision_side_extension_m,self.collision_motion_extent_m=declare_collision_extensions(self)
        self.use_fitted_shapes,self._shape_cache=declare_shape_usage(self)
        if self.use_fitted_shapes:
            self.create_subscription(String,'/perception/fitted_static_shapes',self._fitted_shapes_cb,1)

        # PARAMETER DECLARATION
        self.params = StateMachineParams(self)

        self.ftg_disabled = True  # TODO: fix with global params?

        # update on parameter changes for rate
        self.add_on_set_parameters_callback(self.params.parameters_callback)

        # SUBSCRIPTIONS
        if self.params.test_on_car:
            self.battery_sub = self.create_subscription(VescStateStamped, "/vesc/sensors/core", self.battery_cb, 10)
        else:
            self.battery_level = self.params.volt_threshold + 1

        self.max_speed = None
        self.create_subscription(WpntArray, "/global_waypoints", self.glb_wpnts_cb, 10)
        while self.max_speed is None:  # equivalent of wait for message
            self.get_logger().info("Waiting for global waypoints message", throttle_duration_sec=0.5)
            rclpy.spin_once(self)

        self.glb_wpnts = None
        self.num_glb_wpnts = 0
        self.track_length = 1
        self.gb_max_idx = 10
        self.create_subscription(WpntArray, "/global_waypoints_scaled", self.glb_wpnts_scaled_cb, 10)
        while self.glb_wpnts is None:  # equivalent of wait for message
            self.get_logger().info("Waiting for scaled global waypoints message", throttle_duration_sec=0.5)
            rclpy.spin_once(self)

        self.cur_s = None
        self.cur_d = None
        self._subscribe_state_snapshot(Odometry, '/car_state/frenet/odom', self.car_state_frenet_cb)
        while self.cur_s is None:
            self.get_logger().info("Waiting for car state frenet message", throttle_duration_sec=0.5)
            rclpy.spin_once(self)

        if self.params.mode == 'head_to_head':
            self.current_position = None
            self._subscribe_state_snapshot(PoseStamped, '/car_state/pose', self.car_state_cb)
            while self.current_position is None:
                self.get_logger().info("Waiting for car state pose message", throttle_duration_sec=0.5)
                rclpy.spin_once(self)

            self.last_valid_avoidance_wpnts = None
            self.splini_ttl_counter = 0
            self.avoidance_wpnts = None
            self._subscribe_state_snapshot(OTWpntArray, '/planner/avoidance/otwpnts', self.avoidance_cb)

            self.obstacles = []
            self._subscribe_state_snapshot(ObstacleArray, "/perception/obstacles", self.obstacles_cb)

            self.ftg_counter = 0

        # INITIALIZATIONS
        self.waypoints_dist = self.wpnt_dist
        self.state = StateType(self.params.initial_state)
        self.local_waypoints = WpntArray()
        self.first_visualization = True
        self.x_viz = 0
        self.y_viz = 0

        # choose how to transition between states
        if self.params.mode == 'dummy':
            self.state_transition = dummy_transition
        elif self.params.mode == 'timetrials':
            self.state_transition = timetrials_transition
        elif self.params.mode == 'head_to_head':
            self.state_transition = head_to_head_transition
        else:
            raise NotImplementedError(f"Mode {self.params.mode} not recognized")

        # choose what to do in the different states
        self.state_logic = DefaultStateLogic

        # PUBLICATIONS
        self.state_pub = self.create_publisher(String, 'state', 10)
        self.state_marker_pub = self.create_publisher(Marker, 'state_marker', 10)
        self.loc_wpnt_pub = self.create_publisher(WpntArray, 'local_waypoints', 10)
        self.vis_loc_wpnt_pub = self.create_publisher(MarkerArray, 'local_waypoints/markers', 10)

        # main loop
        self.main_loop = self.create_timer(1 / self.params.rate_hz, self.main_loop_callback)

        # 카운터 초기화
        self.trailing_to_gbtrack_count = 0
        self.trailing_to_gbtrack_counting_threshold = self.params.Trailing_to_GBtrack_counting_threshold

    #############
    # CALLBACKS #
    #############
    def battery_cb(self, msg: VescStateStamped):
        self.battery_level = msg.state.voltage_input

    # glb_wpnts_scaled_cb 함수 (수정: 이석규)
    def glb_wpnts_scaled_cb(self, data: WpntArray):
        """
        Callback function of velocity interpolator subscriber.
        """
        self.glb_wpnts = data.wpnts[:-1]  # exclude last point (because last point == first point)
        self.num_glb_wpnts = len(self.glb_wpnts)
        self.track_length = data.wpnts[-1].s_m
        # Get spacing between wpnts for rough approximations
        self.wpnt_dist = data.wpnts[1].s_m - data.wpnts[0].s_m
        self.waypoints_dist = self.wpnt_dist
        self.gb_max_idx = len(data.wpnts) - 1
        if not hasattr(self,'_footprint_checker'):
            converter=FrenetConverter(np.array([w.x_m for w in data.wpnts]),
                np.array([w.y_m for w in data.wpnts]),np.array([w.psi_rad for w in data.wpnts]))
            self._footprint_checker=FootprintChecker(converter,self.track_length,
                vehicle_length=getattr(self,'vehicle_length',.58),vehicle_width=getattr(self,'vehicle_width',.31),
                front_extension=getattr(self,'collision_front_extension_m',0.),side_extension=getattr(self,'collision_side_extension_m',0.),motion_extent=getattr(self,'collision_motion_extent_m',0.))

        # 로그: 스케일드 웨이포인트 상태
        self.get_logger().debug(f'[WAYPOINTS] track_length={self.track_length:.3f} '
                               f'wpnt_dist={self.wpnt_dist:.4f} gb_max_idx={self.gb_max_idx}')

    # glb_wpnts_cb 함수 (수정: 이석규)
    def glb_wpnts_cb(self, data: WpntArray):
        self.max_speed = max([wpnt.vx_mps for wpnt in data.wpnts])
        # 로그: 글로벌 웨이포인트 최고 속도
        self.get_logger().debug(f'[WAYPOINTS] max_speed (from global) = {self.max_speed:.3f} m/s')

    # _subscribe_state_snapshot 함수는 이석규 담당
    def _subscribe_state_snapshot(self,message_type,topic,callback):
        return self.create_subscription(message_type,topic,callback,1)

    def car_state_frenet_cb(self, msg: Odometry):
        self.cur_s = msg.pose.pose.position.x
        self.cur_d = msg.pose.pose.position.y

    # avoidance_cb 함수 (수정: 이석규)
    def avoidance_cb(self, data: OTWpntArray):
        """Subscribes to spliner waypoints"""
        if len(data.wpnts) > 0:
            # A new snapshot supersedes the old plan even if an intervening
            # empty was dropped, or the new side is still in hysteresis.
            self.last_valid_avoidance_wpnts = None
            self.splini_ttl_counter = int(self.params.splini_ttl * self.params.rate_hz)
            self.avoidance_wpnts = data
        else:
            # An explicit empty plan revokes the previous geometry; silence
            # still uses the existing TTL, but rejection does not.
            self.avoidance_wpnts = data
            self.last_valid_avoidance_wpnts = None
            self.splini_ttl_counter = -1

    # obstacles_cb 함수 (수정: 이석규)
    def obstacles_cb(self, data):
        self._raw_obstacles=list(data.obstacles)
        if len(data.obstacles) != 0:
            self.obstacles = data.obstacles
        else:
            self.obstacles = []

    # _fitted_shapes_cb 함수는 이석규 담당
    def _fitted_shapes_cb(self,message):
        self._shape_cache.update(message.data,self.get_clock().now().nanoseconds)

    # _refresh_shape_geometry 함수는 이석규 담당
    def _refresh_shape_geometry(self):
        checker=getattr(self,'_footprint_checker',None);cache=getattr(self,'_shape_cache',None)
        if not getattr(self,'use_fitted_shapes',False) or cache is None or checker is None:return
        raw=getattr(self,'_raw_obstacles',self.obstacles)
        self.obstacles,polygons=cache.geometry(raw,checker.converter,self.track_length,self.get_clock().now().nanoseconds)
        self._footprint_checker=FootprintChecker(checker.converter,self.track_length,
            vehicle_length=getattr(self,'vehicle_length',.58),vehicle_width=getattr(self,'vehicle_width',.31),
            front_extension=getattr(self,'collision_front_extension_m',0.),side_extension=getattr(self,'collision_side_extension_m',0.),motion_extent=getattr(self,'collision_motion_extent_m',0.),
            obstacle_polygons=polygons)

    def car_state_cb(self, data: PoseStamped):
        x = data.pose.position.x
        y = data.pose.position.y
        rot = Rotation.from_quat([data.pose.orientation.x, data.pose.orientation.y,
                                  data.pose.orientation.z, data.pose.orientation.w])
        rot_euler = rot.as_euler('xyz', degrees=False)
        theta = rot_euler[2]
        self.current_position = [x, y, theta]

    ### Properties to evaulate state transitions
    @property
    def _low_bat(self) -> bool:
        return self.battery_level < self.params.volt_threshold

    @property
    def _check_close_to_raceline(self) -> bool:
        return np.abs(self.cur_d) < self.params.gb_ego_width_m  # [m]

    # _check_ofree 함수 (수정: 이석규)
    @property
    def _check_ofree(self) -> bool:
        if (getattr(self,'_footprint_checker',None) is not None
                and self.last_valid_avoidance_wpnts is not None):
            return self._waypoints_are_clear(self.last_valid_avoidance_wpnts)
        o_free = True
        if self.params.overtake_mode == "spliner":
            if self.last_valid_avoidance_wpnts is not None:
                horizon = self.params.overtaking_horizon_m  # Horizon in front of cur_s [m]
                # A circumscribed circle covers the car's corners at any yaw.
                # lateral_width_ot_m is additional clearance, not car width.
                radius = float(np.hypot(getattr(self,'vehicle_length',.58)/2+getattr(self,'collision_front_extension_m',0.),getattr(self,'vehicle_width',.31)/2+getattr(self,'collision_side_extension_m',0.)))
                clearance = radius + self.params.lateral_width_ot_m
                length = self.track_length
                wrap = lambda s: (s + length / 2) % length - length / 2
                for obs in self.obstacles:
                    dist_to_obj = wrap(obs.s_center - self.cur_s)
                    half_extent = (obs.s_end - obs.s_start) % length / 2
                    if -max(clearance,.65) - half_extent < dist_to_obj < horizon:
                        path = self.last_valid_avoidance_wpnts
                        checker = getattr(self,'_footprint_checker',None)
                        if checker is not None:
                            ahead=[w for w in path if wrap(w.s_m-self.cur_s)>=-.02]
                            if not ahead:
                                return False
                            xy=np.array([[w.x_m for w in ahead],[w.y_m for w in ahead]])
                            psi=np.array([w.psi_rad for w in ahead])
                            actual=getattr(self,'current_position',None)
                            if actual is not None:
                                actual=np.asarray(actual).reshape(-1)
                                if actual.size!=3 or not np.isfinite(actual).all():
                                    return False
                                xy=np.column_stack([actual[:2],xy])
                                psi=np.r_[actual[2],psi]
                            if not checker.clear(xy,psi,[obs],self.params.lateral_width_ot_m):
                                return False
                            continue
                        gaps = np.array([wrap(w.s_m - obs.s_center) for w in path])
                        # Exact round inflation of the retained Frenet box,
                        # rather than its enclosing square. Keep the entire
                        # enclosing vehicle circle and the same .10m margin.
                        # Pad unobserved box depth before inflating by circle.
                        padding = max(.55-clearance,0.)
                        gap_to_box = np.maximum(np.abs(gaps)-half_extent-padding,0.)
                        indices = np.flatnonzero(gap_to_box < clearance)
                        if not len(indices) and path:
                            indices = [int(np.argmin(np.abs(gaps)))]
                        for index in indices:
                            d = path[index].d_m
                            lateral = float(np.sqrt(max(clearance**2-gap_to_box[index]**2,0.)))
                            if (gap_to_box[index] < clearance and d + lateral > obs.d_right
                                    and d - lateral < obs.d_left):
                                o_free = False
                                self.get_logger().info(
                                    "O_FREE False: vehicle footprint intersects obstacle",
                                    throttle_duration_sec=1.0)
                                break
                        if not o_free:
                            break
            else:
                o_free = True
            return o_free
        else:
            self.get_logger().error(f"Unknown overtake planner")
            raise NotImplementedError

    # _waypoints_are_clear 함수는 이석규 담당
    def _waypoints_are_clear(self, path) -> bool:
        """Gate the path actually dispatched, including the current body.

        Check current body against all retained obstacles. Future checks
        retain the original configured overtaking horizon, rather than
        turning every distant history point into an immediate stop.
        """
        if not getattr(self,'_shape_geometry_fresh',False):
            self._refresh_shape_geometry()
        if not self.obstacles:
            return True
        checker=getattr(self,'_footprint_checker',None)
        if checker is None:
            return False
        length=self.track_length
        ahead=[w for w in path if (w.s_m-self.cur_s+length/2)%length-length/2>=-.02]
        if not ahead:
            return False
        xy=np.array([[w.x_m for w in ahead],[w.y_m for w in ahead]])
        psi=np.array([w.psi_rad for w in ahead])
        actual=getattr(self,'current_position',None)
        horizon=self.params.overtaking_horizon_m
        future_obstacles=[o for o in self.obstacles
            if -.65-(o.s_end-o.s_start)%length/2
            < (o.s_center-self.cur_s+length/2)%length-length/2 < horizon]
        if actual is None:
            # Test/replay callers may have path poses only; production has
            # current_position before driving starts.
            return checker.clear(xy,psi,future_obstacles,self.params.lateral_width_ot_m)
        actual=np.asarray(actual).reshape(-1)
        if actual.size!=3 or not np.isfinite(actual).all():
            return False
        if not checker.clear(actual[:2,None],np.array([actual[2]]),self.obstacles,self.params.lateral_width_ot_m):
            return False
        return checker.clear(xy,psi,future_obstacles,self.params.lateral_width_ot_m)

    # _safe_dispatch 함수는 이석규 담당
    def _safe_dispatch(self, path):
        """Brake along the last verified direction, without steering inward.

        A zero-speed centerline fallback can still collide during physical
        deceleration. Preserve only its previous steering coordinates and
        set every reference speed to zero until a new path passes the gate.
        """
        if self._waypoints_are_clear(path):
            self._last_safe_dispatch=list(path)
            return path
        braking=copy.deepcopy(getattr(self,'_last_safe_dispatch',path))
        for waypoint in braking:
            waypoint.vx_mps=0.
        return braking

    @property
    def _check_gbfree(self) -> bool:
        gb_free = True
        horizon = self.params.gb_horizon_m  # Horizon in front of cur_s [m]
        for obs in self.obstacles:
            obs_s = obs.s_center
            gap = (obs_s - self.cur_s) % self.track_length
            if gap < horizon:
                obs_d = obs.d_center
                if abs(obs_d) < self.params.lateral_width_gb_m:
                    gb_free = False
                    break
        return gb_free

    @property
    def _check_enemy_in_front(self) -> bool:
        horizon = self.params.gb_horizon_m  # Horizon in front of cur_s [m]
        for obs in self.obstacles:
            gap = (obs.s_start - self.cur_s) % self.track_length
            if gap < horizon:
                return True
        return False

    @property
    def _check_availability_splini_wpts(self) -> bool:
        if self.avoidance_wpnts is None:
            return False
        elif len(self.avoidance_wpnts.wpnts) == 0:
            return False
        elif (
            abs(time_to_float(self.avoidance_wpnts.header.stamp) - time_to_float(self.avoidance_wpnts.last_switch_time))
            < self.params.splini_hyst_timer_sec
        ):
            self.get_logger().debug(
                f"Still too fresh into the switch...{abs(time_to_float(self.avoidance_wpnts.last_switch_time) - time_to_float(self.get_clock().now().to_msg()))}")
            return False
        else:
            self.last_valid_avoidance_wpnts = self.avoidance_wpnts.wpnts.copy()
            return True

    @property
    def _check_ftg(self) -> bool:
        threshold = self.params.ftg_timer_sec * self.params.rate_hz
        if self.ftg_disabled:
            return False
        else:
            if self.cur_state == StateType.TRAILING and self.cur_vs < self.params.ftg_threshold_speed:
                self.ftg_counter += 1
                self.get_logger().warn(f"[{self.name}] FTG counter: {self.ftg_counter}/{threshold}")
            else:
                self.ftg_counter = 0
            return self.ftg_counter > threshold

    @property
    def _check_emergency_break(self) -> bool:
        emergency_break = False
        if self.obstacles != []:
            horizon = self.emergency_break_horizon
            for obs in self.obstacles:
                dist_to_obj = (obs.s_center - self.cur_s) % self.track_length
                if dist_to_obj < horizon:
                    local_wpnt_idx = np.argmin(
                        np.array([abs(avoid_s.s_m - obs.s_center) for avoid_s in self.local_waypoints.wpnts])
                    )
                    ot_d = self.local_waypoints.wpnts[local_wpnt_idx].d_m
                    ot_obs_dist = ot_d - obs.d_center
                    if abs(ot_obs_dist) < self.params.lateral_width_ot_m:
                        emergency_break = True
                        self.get_logger().info("emergency break")
        else:
            emergency_break = False
        return emergency_break

    ###########
    # HELPERS #
    ###########
    # get_splini_wpts 함수 (수정: 이석규)
    def get_splini_wpts(self) -> WpntArray:
        """Obtain the waypoints by fusing those obtained by spliner with the global ones."""
        splini_glob = self.glb_wpnts.copy()
        if self.last_valid_avoidance_wpnts is not None:
            # Use the real map lattice and its integer point count. A
            # modulo(length/.1) skips slot0 on a41.9046m/420-point map,
            # inserting a centerline kink into an otherwise clear evasion.
            for waypoint in self.last_valid_avoidance_wpnts:
                index=int(np.floor(waypoint.s_m/self.wpnt_dist+.5))%self.num_glb_wpnts
                splini_glob[index]=waypoint
        else:
            self.get_logger().warn(f"No valid avoidance waypoints, passing global waypoints")
        return splini_glob

    # _preserve_avoidance_stop_boundary 함수는 이석규 담당
    def _preserve_avoidance_stop_boundary(self, proposed):
        """Dispatch a verified stopping prefix without an unplanned global tail.

        The normal fused path remains available in other states/modes.
        Admission still checks the current body and every future pose below.
        """
        if not getattr(self,'use_fitted_shapes',False) or self.state!=StateType.OVERTAKE:
            return proposed
        path=getattr(self,'last_valid_avoidance_wpnts',None)
        if not path:return proposed
        terminal=float(path[-1].vx_mps)
        if not np.isfinite(terminal) or not 0.<=terminal<=1e-8:return proposed
        return copy.deepcopy(path)

    ###############
    # PUB HELPERS #
    ###############
    # _pub_local_waypoints 함수 (수정: 이석규)
    def _pub_local_waypoints(self, wpts: WpntArray):
        loc_wpnts = wpts
        now=self.get_clock().now()
        loc_wpnts.header.stamp = now.to_msg()
        loc_wpnts.header.frame_id = "map"

        # The control path must not wait for optional visualization work.
        if len(loc_wpnts.wpnts) == 0:
            self.get_logger().warn("No local waypoints published...")
        else:
            self.loc_wpnt_pub.publish(loc_wpnts)
        if self.vis_loc_wpnt_pub.get_subscription_count()==0:
            return
        previous=getattr(self,'_last_waypoint_visual_ns',None)
        if previous is not None and 0<=now.nanoseconds-previous<200_000_000:
            return
        self._last_waypoint_visual_ns=now.nanoseconds
        loc_markers = MarkerArray()

        for i, wpnt in enumerate(loc_wpnts.wpnts):
            mrk = Marker()
            mrk.header.frame_id = "map"
            mrk.type = mrk.SPHERE
            mrk.scale.x = 0.15
            mrk.scale.y = 0.15
            mrk.scale.z = 0.15
            mrk.color.a = 1.0
            mrk.color.g = 1.0

            mrk.id = i
            mrk.pose.position.x = wpnt.x_m
            mrk.pose.position.y = wpnt.y_m
            mrk.pose.position.z = wpnt.vx_mps / self.max_speed
            mrk.pose.orientation.w = 1.0
            loc_markers.markers.append(mrk)

        self.vis_loc_wpnt_pub.publish(loc_markers)

    def visualize_state(self, state: StateType):
        if self.first_visualization:
            self.first_visualization = False
            x0 = self.glb_wpnts[0].x_m
            y0 = self.glb_wpnts[0].y_m
            x1 = self.glb_wpnts[1].x_m
            y1 = self.glb_wpnts[1].y_m
            xy_norm = (
                -np.array([y1 - y0, x0 - x1]) / np.linalg.norm([y1 - y0, x0 - x1]) * 1.25 * self.glb_wpnts[0].d_left
            )

            self.x_viz = x0 + xy_norm[0]
            self.y_viz = y0 + xy_norm[1]

        mrk = Marker()
        mrk.type = mrk.SPHERE
        mrk.id = int(1)
        mrk.header.frame_id = "map"
        mrk.header.stamp = self.get_clock().now().to_msg()
        mrk.color.a = 1.0
        mrk.color.g = 1.0
        mrk.pose.position.x = float(self.x_viz)
        mrk.pose.position.y = float(self.y_viz)
        mrk.pose.position.z = 0.0
        mrk.pose.orientation.w = 1.0
        mrk.scale.x = 1.0
        mrk.scale.y = 1.0
        mrk.scale.z = 1.0

        if state == StateType.GB_TRACK:
            mrk.color.g = 1.0
        elif state == StateType.OVERTAKE:
            mrk.color.r = 1.0
            mrk.color.g = 1.0
            mrk.color.b = 1.0
        elif state == StateType.TRAILING:
            mrk.color.r = 0.0
            mrk.color.g = 0.0
            mrk.color.b = 1.0
        elif state == StateType.FTGONLY:
            mrk.color.r = 1.0
            mrk.color.g = 0.0
            mrk.color.b = 0.0
        self.state_marker_pub.publish(mrk)

    #############
    # MAIN LOOP #
    #############
    # main_loop_callback 함수 (수정: 이석규)
    def main_loop_callback(self):
        self._refresh_shape_geometry()
        # Inputs cannot change inside one timer callback (single-threaded
        # executor), so nested admission checks reuse this loop's geometry.
        self._shape_geometry_fresh=True
        try:
            self._main_loop_body()
        finally:
            self._shape_geometry_fresh=False

    # _main_loop_body 함수는 이석규 담당
    def _main_loop_body(self):
        self.get_logger().debug(f"Current state: {self.state}")
        if self.params.force_state:
            self.state = self.params.force_state_choice
        else:
            self.state = self.state_transition(self)

        msg = String()
        msg.data = str(self.state)
        self.state_pub.publish(msg)
        self.visualize_state(state=self.state)

        self.local_waypoints.wpnts = self.state_logic(self)
        if (self.params.mode == 'head_to_head'
                and self.params.overtake_mode == 'spliner'):
            self.local_waypoints.wpnts=self._preserve_avoidance_stop_boundary(self.local_waypoints.wpnts)
            self.local_waypoints.wpnts=self._safe_dispatch(self.local_waypoints.wpnts)
        self._pub_local_waypoints(self.local_waypoints)

        if self.params.mode == "head_to_head" and self.params.overtake_mode == "spliner":
            self.splini_ttl_counter -= 1
            if self.splini_ttl_counter <= 0:
                self.last_valid_avoidance_wpnts = None
                self.avoidance_wpnts = WpntArray()
                self.splini_ttl_counter = -1


# defined as entry point in setup.py:
def main(args=None):
    rclpy.init(args=args)
    state_machine = StateMachine()
    rclpy.spin(state_machine)
    state_machine.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

