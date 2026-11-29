import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener, TransformException
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult, ParameterType
from rclpy.parameter import Parameter

from f110_msgs.msg import Obstacle, ObstacleArray, OTWpntArray, Wpnt, WpntArray
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from visualization_msgs.msg import Marker, MarkerArray

import numpy as np
import time
import json
import math
import osqp
from scipy import sparse
from collections import deque
from typing import List, Any, Tuple
from scipy.interpolate import InterpolatedUnivariateSpline as Spline
from frenet_conversion.frenet_converter import FrenetConverter
from frenet_conversion.vehicle_footprint import FootprintChecker, declare_vehicle_dimensions, declare_collision_extensions, DEPTH_UNCERTAINTY, GEOMETRY_UNCERTAINTY
from frenet_conversion.fitted_shapes import declare_shape_usage
from frenet_conversion.lateral_band import forbidden_lateral_band
from frenet_conversion.corridor_topology import CorridorCandidate,passing_side,passing_patterns

class ObstacleSpliner(Node):
    """
    This class implements a ROS node that performs splining around obstacles.

    It subscribes to the following topics:
        - `/perception/obstacles`: Subscribes to the obstacle array.
        - `/car_state/odom_frenet`: Subscribes to the car state in Frenet coordinates.
        - `/global_waypoints`: Subscribes to global waypoints.
        - `/global_waypoints_scaled`: Subscribes to the scaled global waypoints.

    The node publishes the following topics:
        - `/planner/avoidance/markers`: Publishes spline markers.
        - `/planner/avoidance/otwpnts`: Publishes splined waypoints.
        - `/planner/avoidance/considered_OBS`: Publishes markers for the closest obstacle.
        - `/planner/avoidance/propagated_obs`: Publishes markers for the propagated obstacle.
        - `/planner/avoidance/latency`: Publishes the latency of the spliner node. (only if measuring is enabled)
    """

    # __init__ 함수 (수정: 이석규)
    def __init__(self):
        super().__init__('spliner_node')
        self.vehicle_length,self.vehicle_width=declare_vehicle_dimensions(self)
        self.collision_front_extension_m,self.collision_side_extension_m,self.collision_motion_extent_m=declare_collision_extensions(self)
        self.use_fitted_shapes,self._shape_cache=declare_shape_usage(self)
        self._active_shape_polygons={}
        self.declare_parameter('fitted_path_curvature_limit',math.tan(.4189)/(.15875+.17145),ParameterDescriptor(
            read_only=True,type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(from_value=.01,to_value=10.,step=0.)]))
        self.fitted_path_curvature_limit=float(self.get_parameter('fitted_path_curvature_limit').value)
        if self.use_fitted_shapes:
            self.create_subscription(String,'/perception/fitted_static_shapes',self._fitted_shapes_cb,QoSProfile(depth=1))

        # initialize the instance variable
        self.obs = ObstacleArray()
        self.gb_wpnts = None
        self.gb_scaled_wpnts = None
        self.gb_vmax = None
        self.gb_max_idx = None
        self.gb_max_s = None
        self.cur_s = None
        self.cur_d = None
        self.cur_vs = None
        self.lookahead = 10  # in meters [m]
        self.last_switch_time = self.get_clock().now().to_msg()
        self.last_ot_side = ""
        self._scan_queue = deque(maxlen=30)
        self._tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self.create_subscription(LaserScan, '/scan', self._scan_queue.append, qos_profile_sensor_data)

        # Initialize instance variables
        self.declare_parameters(
            namespace='',
            parameters=[
                ('from_bag', False),
                ('measure', False),
            ])
        self.from_bag = self.get_parameter(
            'from_bag').get_parameter_value().bool_value
        self.measuring = self.get_parameter(
            'measure').get_parameter_value().bool_value

        # Setup subscriptions
        self.create_subscription(
            ObstacleArray, '/perception/obstacles', self.obs_cb, QoSProfile(depth=1))
        self.create_subscription(
            Odometry, '/car_state/frenet/odom', self.state_cb, QoSProfile(depth=1))
        self.create_subscription(
            WpntArray, '/global_waypoints', self.gb_cb, QoSProfile(depth=10))
        self.create_subscription(
            WpntArray, '/global_waypoints_scaled', self.gb_scaled_cb, QoSProfile(depth=10))

        # Setup publishers
        self.mrks_pub = self.create_publisher(
            MarkerArray, '/planner/avoidance/markers', QoSProfile(depth=10))
        self.evasion_pub = self.create_publisher(
            OTWpntArray, '/planner/avoidance/otwpnts', QoSProfile(depth=10))
        self.closest_obs_pub = self.create_publisher(
            Marker, '/planner/avoidance/considered_OBS', QoSProfile(depth=10))
        self.pub_propagated = self.create_publisher(
            Marker, '/planner/avoidance/propagated_obs', QoSProfile(depth=10))
        self.diagnostic_pub = self.create_publisher(
            String, '/planner/avoidance/diagnostics', QoSProfile(depth=5))

        # dyn params sub
        self.pre_apex_0 = -4.0
        self.pre_apex_1 = -3.0
        self.pre_apex_2 = -1.5
        self.post_apex_0 = 2.0
        self.post_apex_1 = 3.0
        self.post_apex_2 = 4.0
        self.evasion_dist = 0.55
        self.obs_traj_tresh = 0.3
        self.spline_bound_mindist = 0.25
        self.fixed_pred_time = 0.15
        self.kd_obs_pred = 1.0
        self.avoidance_max_speed = 1.0
        self.avoidance_lateral_accel = 1.5
        self.avoidance_braking_accel = 2.0

        
        pd = ParameterDescriptor(
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(from_value=0.1, to_value=8.0, step=0.001)]
        )
        param_dicts = [
            {'name': 'pre_apex_0', 'default': abs(self.pre_apex_0), 'descriptor': pd},
            {'name': 'pre_apex_1', 'default': abs(self.pre_apex_1), 'descriptor': pd},
            {'name': 'pre_apex_2', 'default': abs(self.pre_apex_2), 'descriptor': pd},
            {'name': 'post_apex_0', 'default': self.post_apex_0, 'descriptor': pd},
            {'name': 'post_apex_1', 'default': self.post_apex_1, 'descriptor': pd},
            {'name': 'post_apex_2', 'default': self.post_apex_2, 'descriptor': pd},
            {'name': 'evasion_dist', 'default': self.evasion_dist, 'descriptor': pd},
            {'name': 'obs_traj_tresh', 'default': self.obs_traj_tresh, 'descriptor': pd},
            {'name': 'spline_bound_mindist', 'default': self.spline_bound_mindist, 'descriptor': pd},
            {'name': 'fixed_pred_time', 'default': self.fixed_pred_time, 'descriptor': pd},
            {'name': 'kd_obs_pred', 'default': self.kd_obs_pred, 'descriptor': pd},
            {'name': 'avoidance_max_speed', 'default': self.avoidance_max_speed, 'descriptor': pd},
            {'name': 'avoidance_lateral_accel', 'default': self.avoidance_lateral_accel, 'descriptor': pd},
            {'name': 'avoidance_braking_accel', 'default': self.avoidance_braking_accel, 'descriptor': pd}
        ]

        self.declare_all_parameters(param_dicts=param_dicts)
        self.static_box_size_prior=float(self.declare_parameter('static_box_size_prior',0.0,
            ParameterDescriptor(description='Optional known static square side length;0 disables',
                floating_point_range=[FloatingPointRange(from_value=0.,to_value=1.,step=0.001)])).value)
        self.reuse_valid_reference=bool(self.declare_parameter('reuse_valid_reference',False).value)
        self.corridor_tracking_reserve=float(self.declare_parameter('corridor_tracking_reserve',.08,
            ParameterDescriptor(description='Soft interior obstacle-band reserve for model growth and tracking error',
                floating_point_range=[FloatingPointRange(from_value=0.,to_value=.3,step=.005)])).value)
        self.planning_rate_hz=float(self.declare_parameter('planning_rate_hz',20.0,
            ParameterDescriptor(description='Planner timer rate; lower only for measured overloaded simulation',
                floating_point_range=[FloatingPointRange(from_value=5.,to_value=20.,step=0.1)])).value)
        for name in ('avoidance_max_speed', 'avoidance_lateral_accel', 'avoidance_braking_accel'):
            setattr(self, name, float(self.get_parameter(name).value))
        self.add_on_set_parameters_callback(self.dyn_param_cb)

        if self.measuring:
            self.latency_pub = self.create_publisher(Float32, '/planner/avoidance/latency', QoSProfile(depth=10))

        # Wait for messages
        self.wait_for_messages()

        # Initialize converter, if required
        self.converter = self.initialize_converter()

        # Create timer
        self._planning_timer=self.create_timer(1/self.planning_rate_hz, self.spliner_loop)

    #################### DYNAMIC PARAMS####################
    def declare_all_parameters(self, param_dicts: List[dict]):
        params = []
        for param_dict in param_dicts:
            param = self.declare_parameter(
                param_dict['name'], param_dict['default'], param_dict['descriptor'])
            params.append(param)
        return params

    # dyn_param_cb 함수 (수정: 이석규)
    def dyn_param_cb(self, params: List[Parameter]):
        """
        Notices the change in the parameters and alters the spline params accordingly
        """
        regulation_names = {'avoidance_max_speed', 'avoidance_lateral_accel', 'avoidance_braking_accel'}
        for param in params:
            if param.name=='corridor_tracking_reserve' and (not np.isfinite(param.value) or not 0.<=param.value<=.3):
                return SetParametersResult(successful=False,reason='Tracking reserve must be finite in [0,0.3]m')
            if param.name=='planning_rate_hz' and (not np.isfinite(param.value) or not 5.<=param.value<=20.):
                return SetParametersResult(successful=False,reason='Planner rate must be finite in [5,20]Hz')
            if param.name=='reuse_valid_reference' and not isinstance(param.value,bool):
                return SetParametersResult(successful=False,reason='Reference reuse must be boolean')
            if param.name=='static_box_size_prior' and (not np.isfinite(param.value) or not 0.<=param.value<=1.):
                return SetParametersResult(successful=False,reason='Static box size must be finite in [0,1]')
            if param.name in regulation_names and (not np.isfinite(param.value) or not .1 <= param.value <= 8.):
                return SetParametersResult(successful=False, reason='Regulation parameters must be finite in [0.1, 8.0]')
        for param in params:
            param_name = param.name
            if param_name in regulation_names:
                setattr(self, param_name, float(param.value))
            elif param_name=='static_box_size_prior':
                self.static_box_size_prior=float(param.value)
            elif param_name=='reuse_valid_reference':
                self.reuse_valid_reference=bool(param.value)
            elif param_name=='corridor_tracking_reserve':
                changed=float(param.value)!=getattr(self,'corridor_tracking_reserve',.08)
                self.corridor_tracking_reserve=float(param.value)
                if changed:
                    # The next normal solve should use the new preference;
                    # do not move ego or weaken any hard collision gate.
                    self._previous_corridor=None
            elif param_name=='planning_rate_hz':
                self.planning_rate_hz=float(param.value)
                timer=getattr(self,'_planning_timer',None)
                period=round(1e9/self.planning_rate_hz)
                if timer is not None and timer.timer_period_ns!=period:
                    timer.timer_period_ns=period
                    timer.reset()
            elif param_name == 'pre_apex_0':
                self.pre_apex_0 = -1 * param.value
            elif param_name == 'pre_apex_1':
                self.pre_apex_1 = -1 * param.value
            elif param_name == 'pre_apex_2':
                self.pre_apex_2 = -1 * param.value
            elif param_name == 'post_apex_0':
                self.post_apex_0 = param.value
            elif param_name == 'post_apex_1':
                self.post_apex_1 = param.value
            elif param_name == 'post_apex_2':
                self.post_apex_2 = param.value
            elif param_name == 'evasion_dist':
                self.evasion_dist = param.value
            elif param_name == 'obs_traj_tresh':
                self.obs_traj_tresh = param.value
            elif param_name == 'spline_bound_mindist':
                self.spline_bound_mindist = param.value
            elif param_name == 'fixed_pred_time':
                self.fixed_pred_time = param.value
            elif param_name == 'kd_obs_pred':
                self.kd_obs_pred = param.value
        
        # Ensure ascending order for spline parameters
        if self.pre_apex_1 < self.pre_apex_0:
            self.get_logger().info("Adjusting pre_apex_1 to ensure ascending order.")
            self.pre_apex_1 = self.pre_apex_0

        if self.pre_apex_2 < self.pre_apex_1:
            self.get_logger().info("Adjusting pre_apex_2 to ensure ascending order.")
            self.pre_apex_2 = self.pre_apex_1

        if self.post_apex_0 < self.pre_apex_2:
            self.get_logger().info("Adjusting post_apex_0 to ensure ascending order.")
            self.post_apex_0 = self.pre_apex_2

        if self.post_apex_1 < self.post_apex_0:
            self.get_logger().info("Adjusting post_apex_1 to ensure ascending order.")
            self.post_apex_1 = self.post_apex_0

        if self.post_apex_2 < self.post_apex_1:
            self.get_logger().info("Adjusting post_apex_2 to ensure ascending order.")
            self.post_apex_2 = self.post_apex_1
        
        spline_params = [
            self.pre_apex_0,
            self.pre_apex_1,
            self.pre_apex_2,
            0,
            self.post_apex_0,
            self.post_apex_1,
            self.post_apex_2,
        ]
        
        self.get_logger().info(
            f" Dynamic reconf triggered new spline params: {spline_params} [m],\n"
            f" evasion apex distance: {self.evasion_dist} [m],\n"
            f" obstacle trajectory treshold: {self.obs_traj_tresh} [m]\n"
            f" obstacle prediciton k_d: {self.kd_obs_pred},    obstacle prediciton constant time: {self.fixed_pred_time} [s] "
        )
        return SetParametersResult(successful=True)

    #################### CALLBACKS####################
    def obs_cb(self, msg: ObstacleArray):
        # Callback function for obstacle data
        self.obs = msg

    # state_cb 함수 (수정: 이석규)
    def state_cb(self, msg: Odometry):
        # A busy planning cycle must not replay a backlog of old poses.
        self._state_stamp_ns=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        # Callback function for car state data
        self.cur_s = msg.pose.pose.position.x
        self.cur_d = msg.pose.pose.position.y
        self.cur_vs = msg.twist.twist.linear.x
        self.cur_vd = msg.twist.twist.linear.y
        q = msg.pose.pose.orientation
        self.cur_yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

    def gb_cb(self, msg: WpntArray):
        # Callback function for global waypoints
        self.gb_wpnts = msg
        if self.gb_vmax is None:
            self.gb_vmax = np.max(
                np.array([wpnt.vx_mps for wpnt in msg.wpnts]))
            self.gb_max_idx = msg.wpnts[-1].id
            self.gb_max_s = msg.wpnts[-1].s_m

    def gb_scaled_cb(self, msg: WpntArray):
        # Callback function for scaled global waypoints
        self.gb_scaled_wpnts = msg

    #################### HELPER FUNCTIONS####################
    def wait_for_messages(self):
        self.get_logger().info('Carstate Node waiting for Odometry messages...')
        state_print = False
        gb_print = False
        scaled_gb_print = False
        waitlist = [self.cur_s, self.gb_wpnts, self.gb_scaled_wpnts]
        while None in waitlist:
            rclpy.spin_once(self)
            if self.cur_s is not None and not state_print:
                self.get_logger().info('Received State message.')
                state_print = True
            if self.gb_wpnts is not None and not gb_print:
                self.get_logger().info('Received Global Waypoints message.')
                gb_print = True
            if self.gb_scaled_wpnts is not None and not scaled_gb_print:
                self.get_logger().info('Received Scaled Global Waypoints message.')
                scaled_gb_print = True
            waitlist = [self.cur_s, self.gb_wpnts, self.gb_scaled_wpnts]
        self.get_logger().info('All required messages received. Continuing...')

    def initialize_converter(self):
        # Initialize any converters or additional components
        waypoint_array = self.gb_wpnts.wpnts
        waypoints_x = [waypoint.x_m for waypoint in waypoint_array]
        waypoints_y = [waypoint.y_m for waypoint in waypoint_array]
        waypoints_psi = [waypoint.psi_rad for waypoint in waypoint_array]
        return FrenetConverter(np.array(waypoints_x), np.array(waypoints_y), np.array(waypoints_psi))

    #################### UTILS FUNCTIONS####################
    # _scan_disk_is_free 함수는 이석규 담당
    @staticmethod
    def _scan_disk_is_free(scan, sensor_pose, center, radius=.25, margin=.10):
        """Require finite returns beyond the complete cached uncertainty disk.

        Inspired by occupancy ray clearing (Nav2 ObstacleLayer). Unknown,
        occluded, partly outside-FOV and invalid rays never clear a box.
        This validates a stored observation, not a new collision footprint.
        """
        ranges = np.asarray(scan.ranges, dtype=float)
        if ranges.size < 3 or scan.angle_increment <= 0 or radius <= 0:
            return False
        sx, sy, yaw = sensor_pose
        dx, dy = float(center[0]) - sx, float(center[1]) - sy
        distance = math.hypot(dx, dy)
        if not np.isfinite([sx, sy, yaw, dx, dy, distance, radius, margin]).all():
            return False
        if distance <= radius or distance + radius + margin >= scan.range_max:
            return False
        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
        middle = (angles[0] + angles[-1]) / 2
        bearing = (math.atan2(dy, dx) - yaw - middle + math.pi) % (2 * math.pi) - math.pi + middle
        half = math.asin(radius / distance)
        full_circle = angles[-1] - angles[0] >= 2 * math.pi - 2 * scan.angle_increment
        if not full_circle and (bearing-half < angles[0] or bearing+half > angles[-1]):
            return False
        errors = (angles - bearing + math.pi) % (2 * math.pi) - math.pi
        values = ranges[np.abs(errors) <= half]
        return bool(values.size >= 3 and np.isfinite(values).all()
                    and np.all(values >= scan.range_min) and np.all(values <= scan.range_max)
                    and np.all(values > distance + radius + margin))

    # _validated_scan_evidence 함수는 이석규 담당
    def _validated_scan_evidence(self):
        """Use the transform at the scan stamp, never an unmatched latest pose."""
        now = self.get_clock().now().nanoseconds
        buffer = getattr(self, '_tf_buffer', None)
        if buffer is None:
            return None
        for scan in reversed(getattr(self, '_scan_queue', [])):
            stamp = scan.header.stamp
            age = (now - (stamp.sec * 1000000000 + stamp.nanosec)) / 1e9
            if not 0 <= age <= .30 or not scan.header.frame_id:
                continue
            try:
                tr = buffer.lookup_transform('map', scan.header.frame_id, Time.from_msg(stamp))
            except TransformException:
                continue
            q = tr.transform.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            p = tr.transform.translation
            return scan, (p.x, p.y, yaw), age
        return None

    # _prune_free_cache 함수는 이석규 담당
    def _prune_free_cache(self, cluster, visible, evidence):
        """Clear only absent static detections contradicted by 3 fresh scans."""
        if not cluster or abs(self.cur_d) >= .2 or evidence is None:
            self._free_evidence = {}
            return cluster
        scan, sensor, age = evidence
        if not 0 <= age <= .30:
            self._free_evidence = {}
            return cluster
        stamp = (scan.header.stamp.sec, scan.header.stamp.nanosec)
        counts = getattr(self, '_free_evidence', {})
        visible_ids = {int(o.id) for o in visible}
        retained, updated = [], {}
        for box in cluster:
            ident = int(box.id)
            if ident in visible_ids or not box.is_static:
                retained.append(box)
                continue
            s_extent = (box.s_end - box.s_start) % self.gb_max_s
            # Cover the complete measured box plus 10 cm uncertainty. A
            # fixed 25 cm disk can overlap a *different* nearby obstacle
            # and remain occluded forever after the original return is gone.
            # A small box still needs a 15 cm disk, 3 distinct fresh finite
            # ray fans and no current detection; size alone never deletes it.
            radius = max(.15, math.hypot(s_extent/2, (box.d_left-box.d_right)/2) + .10)
            xy = self.converter.get_cartesian(np.array([box.s_center]),
                    np.array([(box.d_left+box.d_right)/2]))[:, 0]
            is_free = self._scan_disk_is_free(scan, sensor, xy, radius, .10)
            before, last_stamp = counts.get(ident, (0, None))
            confirmations = (before + 1 if last_stamp != stamp else before) if is_free else 0
            if confirmations >= 3:
                events = getattr(self, '_free_clear_events', [])
                events.append({'id': ident, 's': float(box.s_center), 'scan_stamp': list(stamp),
                               'confirmations': confirmations, 'uncertainty_radius': radius})
                self._free_clear_events = events[-20:]
            else:
                retained.append(box)
                updated[ident] = confirmations, stamp
        self._free_evidence = updated
        return retained

    def _predict_obs_movement(self, obs: Obstacle, mode: str = "constant") -> Obstacle:
        """
        Predicts the movement of an obstacle based on the current state and mode.

        TODO: opponent prediction should be completely isolated for added modularity       

        Args:
            obs (Obstacle): The obstacle to predict the movement for.
            mode (str, optional): The mode for predicting the movement. Defaults to "constant".

        Returns:
            Obstacle: The updated obstacle with the predicted movement.
        """
        # propagate opponent by time dependent on distance
        if (obs.s_center - self.cur_s) % self.gb_max_s < 10:  # TODO make param
            if mode == "adaptive":
                # distance in s coordinate
                cur_s = self.cur_s
                ot_distance = (obs.s_center - cur_s) % self.gb_max_s
                rel_speed = np.clip(self.gb_scaled_wpnts.wpnts[int(
                    cur_s * 10)].vx_mps - obs.vs, 0.1, 10)
                ot_time_distance = np.clip(ot_distance / rel_speed, 0, 5) * 0.5

                delta_s = ot_time_distance * obs.vs
                delta_d = ot_time_distance * obs.vd
                delta_d = -(obs.d_center + delta_d) * \
                    np.exp(-np.abs(self.kd_obs_pred * obs.d_center))

            elif mode == "adaptive_velheuristic":
                opponent_scaler = 0.7
                cur_s = self.cur_s
                ego_speed = self.gb_scaled_wpnts.wpnts[int(cur_s * 10)].vx_mps

                # distance in s coordinate
                ot_distance = (obs.s_center - cur_s) % self.gb_max_s
                rel_speed = (1 - opponent_scaler) * ego_speed
                ot_time_distance = np.clip(ot_distance / rel_speed, 0, 5)

                delta_s = ot_time_distance * opponent_scaler * ego_speed
                delta_d = -(obs.d_center) * \
                    np.exp(-np.abs(self.kd_obs_pred * obs.d_center))

            # propagate opponent by constant time
            elif mode == "constant":
                delta_s = self.fixed_pred_time * obs.vs
                delta_d = self.fixed_pred_time * obs.vd
                # delta_d = -(obs.d_center+delta_d)*np.exp(-np.abs(self.kd_obs_pred*obs.d_center))

            elif mode == "heuristic":
                # distance in s coordinate
                ot_distance = (obs.s_center - self.cur_s) % self.gb_max_s
                rel_speed = 3
                ot_time_distance = ot_distance / rel_speed

                delta_d = ot_time_distance * obs.vd
                delta_d = -(obs.d_center + delta_d) * \
                    np.exp(-np.abs(self.kd_obs_pred * obs.d_center))

            # update
            obs.s_start += delta_s
            obs.s_center += delta_s
            obs.s_end += delta_s
            obs.s_start %= self.gb_max_s
            obs.s_center %= self.gb_max_s
            obs.s_end %= self.gb_max_s

            obs.d_left += delta_d
            obs.d_center += delta_d
            obs.d_right += delta_d

            resp = self.converter.get_cartesian([obs.s_center], [obs.d_center])

            marker = self.xy_to_point(resp[0], resp[1], opponent=True)
            self.pub_propagated.publish(marker)

        return obs

    # _physical_side_committed 함수는 이석규 담당
    def _physical_side_committed(self, cluster):
        """Hold the current side within the complete approach support.

        A distant next encounter can use either topology, but the chosen
        path must still start at the actual pose and pass every hard check.
        Unknown geometry keeps the previous conservative commitment.
        """
        if not cluster:
            return True
        support=max(abs(float(self.pre_apex_0)),2.5)+.55+self._body_radius()+.10+GEOMETRY_UNCERTAINTY
        return any((o.s_start-self.cur_s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2 <= support
                   for o in self._maneuver_boxes(cluster))

    # _topology_has_geometry 함수는 이석규 담당
    def _topology_has_geometry(self,topology,cluster):
        if not cluster:return False
        wrap=lambda s:(s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2
        relevant=[o for o in self._maneuver_boxes(cluster)
                  if wrap(o.s_end-self.cur_s)>=-self._body_radius()-.13]
        return all(o.id in topology and o.id in getattr(self,'_active_shape_polygons',{}) for o in relevant)

    # _fitted_side_change_support 함수는 이석규 담당
    def _fitted_side_change_support(self,topology,cluster):
        # Side commitment is a conservative heuristic for unresolved geometry.
        # Complete fresh fitted geometry permits an opposite-side search,
        # whose candidate must still connect to ego and pass all hard checks.
        wrap=lambda s:(s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2
        relevant=[o for o in self._maneuver_boxes(cluster)
                  if wrap(o.s_end-self.cur_s)>=-self._body_radius()-.13]
        return (bool(relevant) and all(o.id in getattr(self,'_active_shape_polygons',{}) for o in relevant)
                and (not topology or self._topology_has_geometry(topology,cluster)))

    # _check_ot_side_possible 함수 (수정: 이석규)
    def _check_ot_side_possible(self, more_space, cluster=None, connected=False,topology=None) -> bool:
        # TODO make rosparam for cur_d threshold
        physical_side='left' if self.cur_d>0. else 'right'
        if abs(self.cur_d) > 0.5 and more_space != physical_side:
            if connected and self._fitted_side_change_support(topology,cluster or []):return True
            if not connected or self._physical_side_committed(cluster):
                self.get_logger().debug("Can't switch sides within the active approach")
                return False
        return True

    def _more_space(self, obstacle: Obstacle, gb_wpnts: List[Any], gb_idxs: List[int]) -> Tuple[str, float]:
        left_gap = abs(gb_wpnts[gb_idxs[0]].d_left - obstacle.d_left)
        right_gap = abs(gb_wpnts[gb_idxs[0]].d_right + obstacle.d_right)
        min_space = self.evasion_dist + self.spline_bound_mindist

        if right_gap > min_space and left_gap < min_space:
            # Compute apex distance to the right of the opponent
            d_apex_right = obstacle.d_right - self.evasion_dist
            # If we overtake to the right of the opponent BUT the apex is to the left of the raceline, then we set the apex to 0
            if d_apex_right > 0:
                d_apex_right = 0
            return "right", d_apex_right

        elif left_gap > min_space and right_gap < min_space:
            # Compute apex distance to the left of the opponent
            d_apex_left = obstacle.d_left + self.evasion_dist
            # If we overtake to the left of the opponent BUT the apex is to the right of the raceline, then we set the apex to 0
            if d_apex_left < 0:
                d_apex_left = 0
            return "left", d_apex_left
        else:
            candidate_d_apex_left = obstacle.d_left + self.evasion_dist
            candidate_d_apex_right = obstacle.d_right - self.evasion_dist

            if abs(candidate_d_apex_left) <= abs(candidate_d_apex_right):
                # If we overtake to the left of the opponent BUT the apex is to the right of the raceline, then we set the apex to 0
                if candidate_d_apex_left < 0:
                    candidate_d_apex_left = 0
                return "left", candidate_d_apex_left
            else:
                # If we overtake to the right of the opponent BUT the apex is to the left of the raceline, then we set the apex to 0
                if candidate_d_apex_right > 0:
                    candidate_d_apex_right = 0
                return "right", candidate_d_apex_right

    #################### MAIN FUNCTIONS####################
    # spliner_loop 함수 (수정: 이석규)
    def spliner_loop(self):
        # Main loop for the spliner node
        if self.measuring:
            start = time.perf_counter()

        # Sample data
        obs = self.obs
        gb_scaled_wpnts = self.gb_scaled_wpnts.wpnts
        # Continue an active corridor through brief sensor occlusion, and
        # expire its anchor after passing even if no boxes remain visible.
        wpnts, mrks = self.do_spline(obstacles=obs, gb_wpnts=gb_scaled_wpnts)
        if not wpnts.wpnts:
            del_mrk = Marker()
            del_mrk.header.stamp = self.get_clock().now().to_msg()
            del_mrk.action = Marker.DELETEALL
            mrks.markers.append(del_mrk)

        # Publish wpnts and markers
        if self.measuring:
            end = time.perf_counter()
            self.latency_pub.publish(end - start)
        self.evasion_pub.publish(wpnts)
        self.mrks_pub.publish(mrks)

    # _make_footprint_checker 함수는 이석규 담당
    def _make_footprint_checker(self):
        # The checker is an immutable snapshot of fixed body dimensions and
        # the current polygon dict, which is only ever replaced, never edited.
        # Reuse it while those inputs are the same objects (pure efficiency).
        polygons=getattr(self,'_active_shape_polygons',{})
        cached=getattr(self,'_footprint_checker_cache',None)
        if (cached is not None and cached[0] is polygons and cached[1] is self.converter
                and cached[2]==self.gb_max_s):
            return cached[3]
        checker=self._build_footprint_checker(polygons)
        self._footprint_checker_cache=(polygons,self.converter,self.gb_max_s,checker)
        return checker

    # _build_footprint_checker 함수는 이석규 담당
    def _build_footprint_checker(self,polygons):
        return FootprintChecker(self.converter,self.gb_max_s,
            vehicle_length=getattr(self,'vehicle_length',.58),vehicle_width=getattr(self,'vehicle_width',.31),
            front_extension=getattr(self,'collision_front_extension_m',0.),side_extension=getattr(self,'collision_side_extension_m',0.),motion_extent=getattr(self,'collision_motion_extent_m',0.),
            obstacle_polygons=polygons)

    # _fitted_shapes_cb 함수는 이석규 담당
    def _fitted_shapes_cb(self,message):
        self._shape_cache.update(message.data,self.get_clock().now().nanoseconds)

    # _apply_shape_snapshot 함수는 이석규 담당
    def _apply_shape_snapshot(self,obstacles):
        from copy import deepcopy
        self._active_shape_polygons={}
        cache=getattr(self,'_shape_cache',None)
        if not getattr(self,'use_fitted_shapes',False) or cache is None:return obstacles
        cached=getattr(self,'_raw_encounter_cluster',getattr(self,'_active_cluster',[]))
        self._raw_encounter_cluster=deepcopy(cached)
        self._raw_shape_observations={int(o.id):deepcopy(o) for o in list(cached)+list(obstacles.obstacles)}
        combined,polygons=cache.geometry(list(obstacles.obstacles)+list(cached),self.converter,self.gb_max_s,
                                         self.get_clock().now().nanoseconds)
        self._active_shape_polygons=polygons
        message=deepcopy(obstacles);message.obstacles=combined[:len(obstacles.obstacles)]
        self._active_cluster=combined[len(obstacles.obstacles):]
        return message

    # _remember_raw_encounter 함수는 이석규 담당
    def _remember_raw_encounter(self,cluster):
        from copy import deepcopy
        if not getattr(self,'use_fitted_shapes',False):return
        raw=getattr(self,'_raw_shape_observations',{})
        fitted=getattr(self,'_active_shape_polygons',{})
        self._raw_encounter_cluster=[deepcopy(raw.get(int(o.id),o) if int(o.id) in fitted else o) for o in cluster]

    # _body_radius 함수는 이석규 담당
    def _body_radius(self):
        # Depends only on the fixed startup body dimensions and extensions.
        cached=getattr(self,'_body_radius_cache',None)
        if cached is None:
            c=self._make_footprint_checker()
            cached=self._body_radius_cache=float(np.max(np.linalg.norm(c.wall_body_corners,axis=1)))
        return cached

    # _fitted_kinematic_check 함수는 이석규 담당
    def _fitted_kinematic_check(self,xy,force=False):
        if not getattr(self,'use_fitted_shapes',False) or (not force and not getattr(self,'_active_shape_polygons',{})):return True
        if xy.ndim!=2 or xy.shape[0]!=2 or xy.shape[1]<3 or not np.isfinite(xy).all():return False
        if np.any(np.linalg.norm(np.diff(xy,axis=1),axis=0)<1e-6):return False
        _,curvature=self._regulated_speed_profile(xy,np.ones(xy.shape[1]))
        limit=getattr(self,'fitted_path_curvature_limit',math.tan(.4189)/(.15875+.17145))
        return bool(np.isfinite(limit) and limit>0 and np.isfinite(curvature).all() and max(abs(curvature))<=limit)

    # _maneuver_boxes 함수는 이석규 담당
    def _maneuver_boxes(self,boxes):
        """Use the same reference-blocking support for admission and release."""
        clearance=self._body_radius()+.10
        blocking=[o for o in boxes
                  if o.d_right<clearance and o.d_left>-clearance]
        return blocking or boxes

    # _anticipated_static_boxes 함수는 이석규 담당
    def _anticipated_static_boxes(self, measured):
        """Plan for known square size without altering retained measurements.

        Explicit opt-in for the supplied square-obstacle simulation. Its
        maximum axis projection is sqrt(2)*side. The observed midpoint is
        still an estimate, so this is not a guarantee for unknown shapes.
        Larger measured intervals always win; all original margins remain.
        """
        from copy import deepcopy
        size=float(getattr(self,'static_box_size_prior',0.))
        if not np.isfinite(size) or size<=0.:
            return measured
        result=deepcopy(measured)
        projection=math.sqrt(2.)*size
        for obs in result:
            if not obs.is_static:
                continue
            if int(obs.id) in getattr(self,'_active_shape_polygons',{}):
                continue
            center=(obs.d_left+obs.d_right)/2.
            half=max((obs.d_left-obs.d_right)/2.,projection/2.)
            obs.d_right,obs.d_left=center-half,center+half
            half_s=max((obs.s_end-obs.s_start)%self.gb_max_s,projection)/2.
            obs.s_start=(obs.s_center-half_s)%self.gb_max_s
            obs.s_end=(obs.s_center+half_s)%self.gb_max_s
        return result

    # do_spline 함수 (수정: 이석규)
    def do_spline(self, obstacles: ObstacleArray, gb_wpnts: List[Any]) -> Tuple[OTWpntArray, MarkerArray]:
        """Keep a stable corridor until all nearby obstacles have been passed.

        A circle enclosing the configured collision rectangle also covers its
        corners while turning. Lidar can report only the front face of a box,
        so the plateau extends beyond the measured obstacle interval.
        """
        from copy import deepcopy

        started = time.perf_counter()
        obstacles=self._apply_shape_snapshot(obstacles)
        self._reference_reused=False
        self._reference_error_m=None
        self._reference_refresh_status=None
        self._preview_stop_ids=[]
        self._preview_end_s=None
        self._preview_stop_index=None
        self._topology_search_attempts=0
        self._observation_prefix_end_s=None
        wpnts, mrks = OTWpntArray(), MarkerArray()
        length = self.gb_max_s
        wrap = lambda s: (s + length / 2) % length - length / 2
        visible = self._obs_filtering(obstacles)
        cluster = getattr(self, '_active_cluster', [])
        if cluster and not hasattr(self,'_active_anchor_s'):
            self._active_anchor_s=float(cluster[0].s_center)
        cluster = self._prune_free_cache(cluster, visible, self._validated_scan_evidence())
        if cluster:
            origin = self._active_anchor_s
            progress = wrap(self.cur_s - origin)
            # Once the whole car has passed the retained boxes and rejoined
            # the reference corridor, a new obstacle needs a new anchor.
            # Retain the anchor during the lateral maneuver and occlusion.
            body_radius = self._body_radius()
            anticipated=self._anticipated_static_boxes(cluster)
            tail=max(wrap(o.s_end-origin) for o in self._maneuver_boxes(anticipated))
            passed_and_rejoined = progress > tail + 0.55 + body_radius and abs(self.cur_d) < 0.2
            forward_timeout=progress>tail+self.post_apex_2+1.0
            backward_timeout=progress<-self.lookahead-2.0
            if passed_and_rejoined or forward_timeout or backward_timeout:
                self._last_cluster_release = {'s': float(self.cur_s),
                    'cached_ids': [int(o.id) for o in cluster],
                    'reason': 'passed_and_rejoined' if passed_and_rejoined else 'outside_window'}
                # Roadside boxes still constrain future geometry, but must
                # not retain a completed central maneuver with a short path.
                # Reanchor any not-yet-passed observations even if occluded.
                retained={o.id for o in anticipated
                          if wrap(o.s_end-self.cur_s)>=-.55-body_radius}
                cluster=([o for o in cluster if o.id in retained]
                         if passed_and_rejoined or forward_timeout else [])
                if cluster:
                    self._active_anchor_s=float(min(cluster,
                        key=lambda o:wrap(o.s_center-self.cur_s)).s_center)
                self._last_cluster_release['retained_ids']=[int(o.id) for o in cluster]
                self._previous_corridor=None
                self._previous_corridor_topology={}
                self._variable_corridor_active = False
                self._released_side_pending_reset = True
                if abs(self.cur_d) < 0.2:
                    self.last_ot_side = ""

        # A release can occur while still off-center. Clear its metadata
        # when ego later recenters, before acquiring a different encounter.
        if (not cluster and abs(self.cur_d)<.2
                and getattr(self,'_released_side_pending_reset',False)):
            self.last_ot_side=""
            self._released_side_pending_reset=False

        if not cluster and visible:
            self._previous_corridor=None
            self._previous_corridor_topology={}
            ordered = sorted(visible, key=lambda o: wrap(o.s_center - self.cur_s))
            cluster = [deepcopy(ordered[0])]
            self._active_anchor_s=float(cluster[0].s_center)
        if not cluster:
            self._active_cluster = []
            self._remember_raw_encounter([])
            return wpnts, mrks

        origin = self._active_anchor_s
        # Retain already passed members: changing the anchor at the first
        # obstacle moves the path under the car in the middle of the maneuver.
        for candidate in sorted(visible, key=lambda o: wrap(o.s_center - origin)):
            # Similar s alone does not identify a box: two lateral boxes can
            # leave a usable central opening. Fuse only overlapping detections.
            existing = next((o for o in cluster
                             if (o.id==candidate.id or (o.id not in self._active_shape_polygons
                                 and candidate.id not in self._active_shape_polygons))
                             and abs(wrap(o.s_center - candidate.s_center)) < 0.4
                             and candidate.d_right <= o.d_left + 0.10
                             and candidate.d_left >= o.d_right - 0.10), None)
            if existing is not None:
                if candidate.id in self._active_shape_polygons:
                    cluster[cluster.index(existing)]=deepcopy(candidate)
                    continue
                # A later view can reveal a longer rear face. Fuse both
                # longitudinal ends, not only lateral width. Keep the
                # maneuver anchor separate from the refined box midpoint.
                center=existing.s_center
                ends=wrap(np.array([existing.s_start,existing.s_end,
                                    candidate.s_start,candidate.s_end])-center)
                low,high=float(np.min(ends)),float(np.max(ends))
                existing.s_start=(center+low)%length
                existing.s_end=(center+high)%length
                existing.s_center=(center+(low+high)/2.)%length
                existing.d_left = max(existing.d_left, candidate.d_left)
                existing.d_right = min(existing.d_right, candidate.d_right)
                continue
            support=self._maneuver_boxes(self._anticipated_static_boxes(cluster))
            head = min(wrap(o.s_start - origin) for o in support)
            tail = max(wrap(o.s_end - origin) for o in support)
            # Detection order need not match driving order: a nearer box
            # can become visible after the anchor. Extend either end while
            # retaining the anchor and any temporarily occluded members.
            # Include boxes that intersect the current maneuver support,
            # including its body/clearance envelope. Adding the next box's
            # entire approach as well couples distant, incompatible sides.
            padding=.55+self._body_radius()+.10+GEOMETRY_UNCERTAINTY
            forward=max(4.,max(self.post_apex_2,2.5)+padding)
            backward=max(4.,max(abs(self.pre_apex_0),2.5)+padding)
            if (wrap(candidate.s_start-origin)<=tail+forward
                    and wrap(candidate.s_end-origin)>=head-backward):
                cluster.append(deepcopy(candidate))
        self._active_cluster = cluster
        self._remember_raw_encounter(cluster)
        self._measured_cluster=cluster
        cluster=self._anticipated_static_boxes(cluster)

        spacing = gb_wpnts[1].s_m - gb_wpnts[0].s_m
        count = len(gb_wpnts) - 1
        radius = self._body_radius()
        clearance = radius + 0.10  # matches the current state-machine margin
        wall_margin = max(self.spline_bound_mindist, radius + 0.03)
        # A roadside box may constrain an evasion without requiring one.
        # Keep every cached box in collision checks, but let only boxes that
        # intersect the reference corridor determine the hold region/targets.
        maneuver = self._maneuver_boxes(cluster)
        self._maneuver_ids = [int(o.id) for o in maneuver]
        first = min(wrap(o.s_start - origin) for o in maneuver) - 0.55
        last = max(wrap(o.s_end - origin) for o in maneuver) + 0.55
        outside = "left" if gb_wpnts[int(origin / spacing) % count].kappa_radpm < 0 else "right"
        offsets = {
            "left": max(0.0, max(o.d_left for o in maneuver) + self.evasion_dist),
            "right": min(0.0, min(o.d_right for o in maneuver) - self.evasion_dist),
        }
        # Werling/PythonRobotics principle: sample alternatives, reject hard
        # constraint violations, then rank feasible paths. Reuse the existing
        # quintic-in-s corridor; do not import a second driving controller.
        profiles = []
        for approach in dict.fromkeys([max(abs(self.pre_apex_0), 2.5), 3.2, 2.5]):
            departure = max(self.post_apex_2, 2.5)
            lo = origin + first - approach
            hi = origin + last + departure
            raw_s = np.arange(np.floor(lo / spacing), np.ceil(hi / spacing) + 1) * spacing
            relative_s = raw_s - origin
            enter = np.clip((relative_s - (first - approach)) / approach, 0.0, 1.0)
            leave = np.clip(((last + departure) - relative_s) / departure, 0.0, 1.0)
            smooth = lambda t: t * t * t * (10.0 + t * (-15.0 + 6.0 * t))
            shape = np.minimum(smooth(enter), smooth(leave))
            ss = raw_s % length
            indices = np.rint(ss / spacing).astype(int) % count
            lower = np.array([-gb_wpnts[i].d_right + wall_margin for i in indices])
            upper = np.array([gb_wpnts[i].d_left - wall_margin for i in indices])
            masks = [(obs, np.abs(wrap(ss - obs.s_center)) <=
                      max(0.55, clearance) + (obs.s_end - obs.s_start) % length / 2)
                     for obs in cluster]
            profiles.append((shape, ss, indices, lower, upper, masks))

        rejected = {'wall': 0, 'obstacle': 0, 'side': 0, 'continuity': 0}
        # evaluate 함수는 이석규 담당
        def evaluate(side, apex):
            physical_side='left' if self.cur_d>0. else 'right'
            if abs(self.cur_d) > 0.5 and side != physical_side:
                rejected['side'] += 1
                return None
            for shape, ss, indices, lower, upper, masks in profiles:
                ds = apex * shape
                closest = int(np.argmin(np.abs(wrap(ss-self.cur_s))))
                if (abs(wrap(ss[closest]-self.cur_s)) < .2
                        and abs(ds[closest]-self.cur_d) > .20):
                    rejected['continuity'] += 1
                    continue
                if np.any((ds < lower) | (ds > upper)):
                    rejected['wall'] += 1
                    continue
                if any(np.any(near & (ds + clearance > obs.d_right) &
                              (ds - clearance < obs.d_left)) for obs, near in masks):
                    rejected['obstacle'] += 1
                    continue
                return side, ds, ss, indices, float(apex)
            return None

        variable_active=bool(getattr(self,'_variable_corridor_active',False))
        # Active QP always replaces these candidates (or fails closed).
        # Avoid spending another planning cycle searching unused apexes.
        candidates = [] if variable_active else [candidate for side, apex in offsets.items()
                      if (candidate := evaluate(side, apex)) is not None]
        precomputed_variable=None
        if not candidates and not variable_active:
            # A connected QP can be available even when both comfort paths
            # fail. Try it before the expensive constant-apex grid search.
            precomputed_variable=self._bounded_variable_corridor(profiles[0],cluster,clearance)
            if precomputed_variable:
                candidates=precomputed_variable
                variable_active=True
                self._variable_corridor_active=True
        # A comfort offset can fail at a narrow wall while the other side
        # remains feasible. Before crossing an obstacle, sample smaller
        # offsets on the previously selected side while still near center.
        # Use the same full-body and wall checks for every additional path.
        missing_previous_side = (bool(self.last_ot_side) and abs(self.cur_d) <= .2
                                 and not any(c[0] == self.last_ot_side for c in candidates))
        fallback = (not candidates or missing_previous_side) and not variable_active
        if fallback:
            # Comfort offset is a preference, not a physical safety boundary.
            # Include the center and intermediate offsets for narrow openings.
            road = gb_wpnts[int(origin / spacing) % count]
            samples = np.arange(np.ceil((-road.d_right + wall_margin) / 0.05),
                                np.floor((road.d_left - wall_margin) / 0.05) + 1) * 0.05
            for apex in sorted(samples, key=abs):
                side = ('left' if apex > 0 else 'right' if apex < 0
                        else self.last_ot_side or 'left')
                candidate = evaluate(side, float(apex))
                if candidate is not None:
                    candidates.append(candidate)
            if (not candidates or (missing_previous_side
                    and not any(c[0] == self.last_ot_side for c in candidates))):
                # A fixed grid can skip a narrow opening between two samples.
                # Sample each feasible apex interval derived from the same
                # body/wall constraints, without reducing any safety margin.
                for apex in self._feasible_apex_samples(profiles, clearance):
                    side = ('left' if apex > 0 else 'right' if apex < 0
                            else self.last_ot_side or 'left')
                    candidate = evaluate(side, apex)
                    if candidate is not None:
                        candidates.append(candidate)
        # A constant apex may not fit a corner even when a tapering corridor
        # does. Once selected, retain this representation for the maneuver.
        checker=self._make_footprint_checker()
        checked=[]
        for candidate in candidates:
            side,ds,ss,indices,apex=candidate
            xy= self.converter.get_cartesian(ss,ds)
            psi=np.arctan2(np.gradient(xy[1]),np.gradient(xy[0]))
            future=wrap(ss-self.cur_s)>=0.
            if checker.clear(xy[:,future],psi[future],cluster) and self._fitted_kinematic_check(xy[:,future]):checked.append(candidate)
        candidates=checked
        narrow_constant=False
        if candidates:
            chosen=next((c for c in candidates if c[0]==self.last_ot_side),min(candidates,key=lambda c:abs(c[4])))
            _,cd,cs,ci,_=chosen
            margin=max(self.spline_bound_mindist,self._body_radius()+.03)
            reserve=np.minimum(cd-np.array([-gb_wpnts[i].d_right+margin for i in ci]),
                               np.array([gb_wpnts[i].d_left-margin for i in ci])-cd)
            future=wrap(cs-self.cur_s)>=0.
            narrow_constant=bool(np.any(future) and np.min(reserve[future])<.08)
        if not candidates or narrow_constant or getattr(self, '_variable_corridor_active', False):
            variable=precomputed_variable
            if variable is None:
                variable=self._revalidated_previous_corridor(cluster)
                if variable and self._observation_refresh_due(cluster):
                    # Reuse protects against tracking-target drift, but a
                    # growing partial observation can consume its reserve
                    # before the hard collision check fails. Try the same
                    # connected QP early; retain only the already rechecked
                    # reference if no replacement passes its hard checks.
                    refreshed=self._bounded_variable_corridor(profiles[0],cluster,clearance)
                    if refreshed:
                        variable=refreshed
                        self._reference_reused=False
                        self._reference_refresh_status='replaced'
                    else:
                        self._reference_refresh_status='retained_hard_valid'
                elif not variable:
                    variable=self._bounded_variable_corridor(profiles[0],cluster,clearance)
            if variable:
                candidates = variable
                self._variable_corridor_active = True
            elif getattr(self, '_variable_corridor_active', False):
                candidates = []
        if not candidates and getattr(self,'use_fitted_shapes',False):
            candidates=self._observation_progress_corridor(profiles[0],cluster,clearance)
            if candidates:self._variable_corridor_active=True
        if not candidates:
            self._corridor_diagnostic(visible, cluster, rejected, candidates, fallback, started)
            # Structured rejection diagnostics above retain every reason.
            # Even a throttled INFO call performs costly caller inspection.
            self.get_logger().debug("No vehicle-width corridor: "+str(getattr(self,'_variable_solver_events',[])), throttle_duration_sec=1.0)
            return wpnts, mrks

        # Keep an available side for the complete active maneuver, even
        # while crossing d=0. Cache clearing may move the anchor at that
        # instant; choosing the shorter opposite path would cut the box.
        # A passed, centered cluster explicitly releases this preference.
        preferred = next((c for c in candidates if c[0] == self.last_ot_side), None)
        chosen=preferred if preferred is not None else min(candidates,key=self._initial_corridor_key)
        side,ds,ss,indices,apex=chosen
        topology=getattr(chosen,'topology',{})
        observation_end=getattr(chosen,'observation_end',None)
        if observation_end is not None:self._observation_prefix_end_s=float(ss[-1])
        start_delta=(ss[0]-self.cur_s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2
        connected=abs(start_delta)<=.1 and abs(ds[0]-self.cur_d)<=.05
        # Retained paths start behind ego. Their reuse validator checks the
        # current interpolated position/heading, actual body and full future
        # corridor; the historical first waypoint is not their connection.
        connected=connected or self._reference_reused
        if not self._check_ot_side_possible(side,cluster=cluster,connected=connected,topology=topology):
            self._corridor_diagnostic(visible, cluster, rejected, candidates, fallback, started)
            return wpnts, mrks

        xy = self.converter.get_cartesian(ss, ds)
        psi = np.arctan2(np.gradient(xy[1]), np.gradient(xy[0]))
        # speed_scaler already applies the requested global factor. Keep
        # that profile once; wall/curvature/braking/cap regulators follow.
        reference = np.array([gb_wpnts[j].vx_mps for j in indices])
        lower,upper=self._oriented_wall_band(ss,ds,psi)
        reference=self._forward_wall_regulated_reference(reference,ds,lower,upper,ss,
            getattr(self,'avoidance_max_speed',1.0))
        reference=self._reference_with_uncovered_stop(reference,ss,obstacles.obstacles,xy,psi)
        if observation_end is not None:
            reference=np.minimum(reference,.8)
            reference[-1]=0.
        stop=getattr(self,'_preview_stop_index',None)
        if stop is not None and stop<len(ss)-1:
            if stop<2:
                self._corridor_diagnostic(visible,cluster,rejected,[],fallback,started)
                return wpnts,mrks
            ss,ds,indices,psi,reference=[a[:stop+1] for a in (ss,ds,indices,psi,reference)]
            xy=xy[:,:stop+1]
        if observation_end is not None and not self._observation_prefix_is_brakeable(xy):
            self._observation_prefix_end_s=None
            self._corridor_diagnostic(visible,cluster,rejected,[],fallback,started)
            return wpnts,mrks
        speeds, curvature = self._regulated_speed_profile(xy, reference,
            max_speed=getattr(self, 'avoidance_max_speed', 1.0),
            lateral_accel=getattr(self, 'avoidance_lateral_accel', 1.5),
            braking_accel=getattr(self, 'avoidance_braking_accel', 2.0))
        for i, (s, d, gb_index) in enumerate(zip(ss, ds, indices)):
            speed = speeds[i]
            waypoint = self.xyv_to_wpnts(s=s, d=d, x=xy[0, i], y=xy[1, i], v=speed, wpnts=wpnts)
            waypoint.psi_rad = float(psi[i])
            waypoint.kappa_radpm = float(curvature[i])
            wpnts.wpnts.append(waypoint)
            mrks.markers.append(self.xyv_to_markers(xy[0, i], xy[1, i], speed, mrks))
        wpnts.header.stamp = self.get_clock().now().to_msg()
        wpnts.header.frame_id = "map"
        wpnts.ot_side, wpnts.ot_line = side, outside
        # Acquiring the first path is not a reversal of an established side.
        correcting_label=(abs(self.cur_d)>.5 and side==('left' if self.cur_d>0. else 'right'))
        continuing_topology=bool(topology) and topology==getattr(self,'_previous_corridor_topology',{})
        wpnts.side_switch = bool(self.last_ot_side) and side != self.last_ot_side and not correcting_label and not continuing_topology
        if wpnts.side_switch:
            self.last_switch_time = self.get_clock().now().to_msg()
        wpnts.last_switch_time = self.last_switch_time
        self.last_ot_side = side
        self._previous_corridor = (ss.copy(), ds.copy())
        self._previous_corridor_topology=dict(topology)
        self._previous_corridor_anchor=self._active_anchor_s
        if not self._reference_reused:
            self._previous_corridor_model=deepcopy(cluster)
        self._corridor_diagnostic(visible, cluster, rejected, candidates, fallback, started)
        return wpnts, mrks

    # _reference_with_uncovered_stop 함수는 이석규 담당
    def _reference_with_uncovered_stop(self,reference,ss,tracked,xy,psi):
        """Keep a braking boundary before an uncovered next static blocker.

        Do not merge its topology into this maneuver. Mark only the current
        checked path's last speed zero; the existing Cartesian-arc backward
        envelope then brakes before the handover. Coverage requires the
        actual oriented footprint to clear every relevant tracked box.
        An intersecting path is truncated at its last clear sample, before
        marking the braking boundary. Tracker memory remains relevant in
        occlusion, even when it cannot seed new geometry.
        """
        values=np.asarray(reference,dtype=float);positions=np.asarray(ss,dtype=float)
        self._preview_stop_ids=[];self._preview_end_s=None
        self._preview_stop_index=None
        if (values.ndim!=1 or positions.shape!=values.shape or len(values)<3
                or np.shape(xy)!=(2,len(values)) or np.shape(psi)!=values.shape
                or not np.isfinite(xy).all() or not np.isfinite(psi).all()
                or not np.isfinite(np.r_[values,positions,self.cur_s,self.gb_max_s]).all()
                or self.gb_max_s<=0 or np.any(values<0)):
            return np.zeros_like(values)
        wrap=lambda s:(s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2
        relative=wrap(positions-self.cur_s)
        end=float(np.max(relative));future=np.flatnonzero(relative>=-.02)
        if end<-.02:return np.zeros_like(values)
        clearance=self._body_radius()+.10
        checker=self._make_footprint_checker()
        stop=len(values)-1
        for box in self._anticipated_static_boxes([o for o in tracked if o.is_static]):
            if (not np.isfinite([box.s_start,box.s_end,box.d_right,box.d_left]).all()
                    or box.d_right>box.d_left):
                return np.zeros_like(values)
            ahead=float(wrap(box.s_start-self.cur_s))
            tail=float(wrap(box.s_end-self.cur_s))
            if ahead>=self.lookahead or tail<-clearance-DEPTH_UNCERTAINTY-GEOMETRY_UNCERTAINTY:
                continue
            blocked=checker.blocked(xy[:,future],psi[future],box,.10)
            if np.any(blocked):
                stop=min(stop,max(0,int(future[np.flatnonzero(blocked)[0]])-1))
                self._preview_stop_ids.append(int(box.id))
            elif end<ahead and box.d_right<clearance and box.d_left>-clearance:
                self._preview_stop_ids.append(int(box.id))
        result=values.copy()
        if self._preview_stop_ids:
            result[stop:]=0.
            self._preview_stop_index=stop
            self._preview_end_s=float(positions[stop])
            self._preview_stop_cycles=getattr(self,'_preview_stop_cycles',0)+1
        return result

    # _initial_corridor_key 함수는 이석규 담당
    def _initial_corridor_key(self,candidate):
        """Prefer tracking room before acquiring a side, then shorter offset.

        Both candidates already pass the unchanged body/obstacle/wall gates.
        Ranking only by apex can choose a5mm wall reserve over a19cm one.
        Cap this soft preference at the configured reserve, so equally roomy
        paths keep the old smaller-offset preference. An established side is
        selected by the caller first and is never reversed by this ranking.
        """
        _,ds,ss,_,apex=candidate
        target=float(getattr(self,'corridor_tracking_reserve',.08))
        if len(ss)<3 or not np.isfinite(target) or target<0.:
            return (float('inf'),float('inf'))
        xy=self.converter.get_cartesian(ss,ds)
        psi=np.arctan2(np.gradient(xy[1]),np.gradient(xy[0]))
        low,high=self._oriented_wall_band(ss,ds,psi)
        future=(ss-self.cur_s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2>=-.02
        if not future.any() or not np.isfinite(np.r_[ds,low,high]).all():
            return (float('inf'),float('inf'))
        reserve=float(np.min(np.minimum(ds[future]-low[future],high[future]-ds[future])))
        return (-min(max(reserve,0.),target),abs(apex))

    # _observation_refresh_due 함수는 이석규 담당
    def _observation_refresh_due(self,cluster):
        """Try a new reference after >=15mm outward growth, at most2Hz.

        This is scheduling of a normal hard-checked replan, not permission
        to retain a blocked path or reduce the vehicle/wall clearance.
        Compare against the model of the accepted reference, not the last
        observation, so gradual growth also accumulates to the threshold.
        """
        previous=getattr(self,'_previous_corridor_model',None)
        if previous is None:return False
        old={o.id:o for o in previous}
        wrap=lambda s:(s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2
        growth=any(o.id not in old or max(
            o.d_left-old[o.id].d_left,old[o.id].d_right-o.d_right,
            wrap(old[o.id].s_start-o.s_start),wrap(o.s_end-old[o.id].s_end))>=.015
            for o in cluster)
        now=time.monotonic()
        if not growth or now-getattr(self,'_last_reference_refresh_time',-float('inf'))<.5:
            return False
        self._last_reference_refresh_time=now
        return True

    # _revalidated_previous_corridor 함수는 이석규 담당
    def _revalidated_previous_corridor(self,cluster):
        """Keep a safe tracking target instead of anchoring away its error.

        Revalidate the full future reference and actual body every cycle.
        New blocking geometry, changed encounter, large error or insufficient
        coverage always returns to a fresh connected QP or an empty path.
        """
        previous=getattr(self,'_previous_corridor',None)
        if (not getattr(self,'reuse_valid_reference',False) or previous is None
                or self.last_ot_side not in ('left','right')
                or getattr(self,'_previous_corridor_anchor',None)!=self._active_anchor_s):
            return []
        ss,ds=previous
        topology=getattr(self,'_previous_corridor_topology',{})
        if topology and not self._topology_has_geometry(topology,cluster):return []
        if len(ss)<3 or not np.isfinite([self.cur_s,self.cur_d]).all():return []
        wrap=lambda s:(s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2
        delta=wrap(ss-self.cur_s);future=delta>=-.02
        tail=max(float(wrap(o.s_end-self.cur_s)) for o in cluster)
        if not future.any() or np.max(delta)<tail+.55+self._body_radius():
            return []
        order=np.argsort(delta)
        error=abs(self.cur_d-float(np.interp(0.,delta[order],ds[order])))
        self._reference_error_m=error
        if error>.25:return []
        xy=self.converter.get_cartesian(ss,ds)
        psi=np.arctan2(np.gradient(xy[1]),np.gradient(xy[0]))
        nearest=int(np.argmin(np.abs(delta)))
        yaw=float(getattr(self,'cur_yaw',psi[nearest]))
        angle=math.atan2(math.sin(yaw-psi[nearest]),math.cos(yaw-psi[nearest]))
        if not np.isfinite(yaw) or abs(angle)>.35:return []
        spacing=self.gb_scaled_wpnts.wpnts[1].s_m-self.gb_scaled_wpnts.wpnts[0].s_m
        count=len(self.gb_scaled_wpnts.wpnts)-1
        indices=np.rint(ss/spacing).astype(int)%count
        checker=self._make_footprint_checker()
        current=self.converter.get_cartesian(np.array([self.cur_s]),np.array([self.cur_d]))
        current_low,current_high=self._oriented_wall_band(np.array([self.cur_s]),
            np.array([self.cur_d]),np.array([yaw]))
        if self.cur_d<current_low[0]-1e-6 or self.cur_d>current_high[0]+1e-6:
            return []
        if (not checker.clear(current,np.array([yaw]),cluster,.10)
                or not checker.clear(xy[:,future],psi[future],cluster,.10)
                or not checker.clear_walls(current,np.array([yaw]),self.gb_scaled_wpnts.wpnts,.03)
                or not checker.clear_walls(xy[:,future],psi[future],self.gb_scaled_wpnts.wpnts,.03)):
            return []
        lower,upper=self._oriented_wall_band(ss,ds,psi)
        if np.any(ds[future]<lower[future]-1e-6) or np.any(ds[future]>upper[future]+1e-6):
            return []
        if not self._fitted_kinematic_check(xy[:,future]):return []
        self._reference_reused=True
        self._variable_solver_events=[{'status':'revalidated_reference'}]
        side=passing_side(topology,cluster,self.cur_s,self.cur_d,self.gb_max_s,self._body_radius()) if topology else self.last_ot_side
        return [CorridorCandidate(side,ds.copy(),ss.copy(),indices,float(ds[np.argmax(np.abs(ds))]),topology)]

    # _oriented_wall_band 함수는 이석규 담당
    def _oriented_wall_band(self,ss,ds,psi,corner_data=None):
        """Linearized corner bounds plus original25cm center reserve.

        The exact Cartesian wall-segment checker remains authoritative.
        Adjacent width samples conservatively cover projection rounding.
        """
        road=self.gb_scaled_wpnts.wpnts;spacing=road[1].s_m-road[0].s_m;count=len(road)-1
        indices=np.rint(ss/spacing).astype(int)%count
        low=np.array([-road[i].d_right+self.spline_bound_mindist for i in indices])
        high=np.array([road[i].d_left-self.spline_bound_mindist for i in indices])
        if corner_data is None:
            xy=self.converter.get_cartesian(ss,ds);cs,sn=np.cos(psi),np.sin(psi)
            corners=self._make_footprint_checker().wall_body_corners
            cx=xy[0]+corners[:,0,None]*cs-corners[:,1,None]*sn
            cy=xy[1]+corners[:,0,None]*sn+corners[:,1,None]*cs
            projected_s,projected_d=self.converter.get_frenet(cx.ravel(),cy.ravel())
            projected_s=projected_s.reshape(4,-1);shift=projected_d.reshape(4,-1)-ds
        else:projected_s,shift=corner_data
        ci=np.rint(projected_s/spacing).astype(int)%count
        left=np.array([w.d_left for w in road[:-1]]);right=np.array([w.d_right for w in road[:-1]])
        left=np.minimum.reduce([left[ci],left[(ci-1)%count],left[(ci+1)%count]])
        right=np.minimum.reduce([right[ci],right[(ci-1)%count],right[(ci+1)%count]])
        return np.maximum(low,np.max(-right+.03-shift,axis=0)),np.minimum(high,np.min(left-.03-shift,axis=0))

    # _observation_braking_distance 함수는 이석규 담당
    def _observation_braking_distance(self):
        brake=float(getattr(self,'avoidance_braking_accel',2.))
        speed=float(np.hypot(self.cur_vs,getattr(self,'cur_vd',0.)))
        if not np.isfinite([brake,speed]).all() or brake<=0:return None
        return speed*speed/(2*brake)+.15*speed+.05

    # _observation_prefix_is_brakeable 함수는 이석규 담당
    def _observation_prefix_is_brakeable(self,xy):
        required=self._observation_braking_distance()
        values=np.asarray(xy,dtype=float)
        if required is None or values.ndim!=2 or values.shape[0]!=2 or values.shape[1]<3 or not np.isfinite(values).all():return False
        arc=float(np.linalg.norm(np.diff(values,axis=1),axis=0).sum())
        return arc>=required

    # _observation_progress_corridor 함수는 이석규 담당
    def _observation_progress_corridor(self,profile,cluster,clearance):
        """Recede only to a fully checked stopping point before an unseen box.

        A complete long-horizon side can be infeasible while a short, safe
        approach reveals the occluded object's second face. Unresolved raw
        geometry stays in every constraint and exact footprint check.
        """
        wrap=lambda s:(s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2
        unknown=[o for o in self._maneuver_boxes(cluster)
                 if o.id not in getattr(self,'_active_shape_polygons',{})
                 and wrap(o.s_end-self.cur_s)>-.1]
        if not unknown:return []
        # Acquire geometry before entering a pose that cannot turn around
        # the box. Collision-only stopping distance leaves too little room
        # for a newly confirmed opposite-side path in a tight bend.
        stop=min(wrap(o.s_start-self.cur_s)-self._body_radius()-.10-GEOMETRY_UNCERTAINTY-DEPTH_UNCERTAINTY-.05-.35 for o in unknown)
        stop=min(stop,4.)
        required=self._observation_braking_distance()
        if required is None or not np.isfinite(stop) or stop<max(.15,required):return []
        return self._bounded_variable_corridor(profile,cluster,clearance,allow_mixed=False,observation_end=stop)

    # _bounded_variable_corridor 함수는 이석규 담당
    def _bounded_variable_corridor(self, profile, cluster, clearance, guesses=None, refinement=0,topology=None,allow_mixed=True,observation_end=None):
        """Minimum-derivative path inside a full-body obstacle-free band.

        Inspired by Apollo's bounded piecewise-jerk optimization: choose a
        topology, constrain d at every sample, then penalize d', d'', d'''.
        This is a separate small QP, not a reproduction of Apollo's planner.
        Every output is checked again using the existing hard constraints.
        """
        shape, ss, indices, road_lower, road_upper, masks = profile
        wrap = lambda s: (s+self.gb_max_s/2) % self.gb_max_s-self.gb_max_s/2
        # The first center pose is the actual current center. Starting at a
        # historical center rechecks an extra rear body that will not travel
        # there again, and can close an otherwise valid narrow corridor.
        spacing=float((ss[1]-ss[0]) % self.gb_max_s)
        map_spacing=spacing
        if observation_end is not None:
            if not np.isfinite(observation_end) or observation_end<=0:return []
            # Keep at least13samples in a short observation prefix, while
            # map lookup continues to use the original raceline spacing.
            spacing=min(spacing,float(observation_end)/12.)
        old_delta=wrap(ss-self.cur_s);order=np.argsort(old_delta)
        delta_grid=np.arange(0.,float(np.max(old_delta))+spacing*.1,spacing)
        if observation_end is not None:delta_grid=delta_grid[delta_grid<=observation_end]
        shape=np.interp(delta_grid,old_delta[order],shape[order])
        ss=(self.cur_s+delta_grid)%self.gb_max_s
        count=len(self.gb_scaled_wpnts.wpnts)-1
        indices=np.rint(ss/map_spacing).astype(int)%count
        wall_margin=self.spline_bound_mindist
        road_lower=np.array([-self.gb_scaled_wpnts.wpnts[i].d_right+wall_margin for i in indices])
        road_upper=np.array([self.gb_scaled_wpnts.wpnts[i].d_left-wall_margin for i in indices])
        n = len(ss)
        if n < 9:
            return []
        h = float((ss[1]-ss[0]) % self.gb_max_s)
        eye = sparse.eye(n, format='csc')
        before=sparse.eye(n,format='csc')[:-1,:]
        after=sparse.eye(n,format='csc')[1:,:]
        difference=after-before
        delta = wrap(ss-self.cur_s)
        near = [0]
        slope = float(getattr(self, 'cur_vd', 0.))/max(abs(self.cur_vs), .3)
        if hasattr(self,'cur_yaw'):
            road = self.gb_scaled_wpnts.wpnts[indices[int(np.argmin(np.abs(delta)))]]
            angle = math.atan2(math.sin(self.cur_yaw-road.psi_rad),math.cos(self.cur_yaw-road.psi_rad))
            if abs(angle) < 1.0:
                slope = (1-road.kappa_radpm*self.cur_d)*math.tan(angle)
        slope = float(np.clip(slope, -.8, .8))
        anchor = self.cur_d+slope*delta[near]
        # Soft continuity against the previous accepted path ahead of ego.
        reference, weights = np.zeros(n), np.full(n,.5)
        previous = getattr(self, '_previous_corridor', None)
        if previous is not None:
            ps, pd = previous
            order = np.argsort(wrap(ps-self.cur_s))
            valid = (delta >= -.3) & (delta <= 1.5)
            reference[valid] = np.interp(delta[valid], wrap(ps-self.cur_s)[order], pd[order])
            weights[valid] += 10.
        # Explicit d,d',d'' states avoid the ill-conditioned h^-6 finite
        # difference Hessian. Constant-jerk transitions are linear equalities.
        p = 2*sparse.block_diag([sparse.diags(weights),2*eye,
                               10*eye+3*(difference.T@difference)/h**2],format='csc')
        zero=sparse.csc_matrix((n-1,n))
        position=sparse.hstack([difference,-h*before,-h*h*(before/3+after/6)])/h**2
        velocity=sparse.hstack([zero,difference,-h*(before+after)/2])/h
        constraint=sparse.vstack([sparse.eye(3*n),position,velocity],format='csc')
        candidates = []
        self._variable_solver_events = []
        checker = self._make_footprint_checker()
        ref_heading = np.array([self.gb_scaled_wpnts.wpnts[i].psi_rad for i in indices])
        sides = ([passing_side(topology,cluster,self.cur_s,self.cur_d,self.gb_max_s,self._body_radius())]
                 if topology is not None else list(dict.fromkeys([self.last_ot_side,'left','right'])))
        next_guesses={}
        for side in sides:
            physical_side='left' if self.cur_d>0. else 'right'
            if not side or (abs(self.cur_d) > .5 and side != physical_side
                            and self._physical_side_committed(cluster) and not self._fitted_side_change_support(topology,cluster)):
                continue
            if guesses is not None and side in guesses and len(guesses[side])==n:
                guess=guesses[side]
            elif previous is not None:
                guess=np.interp(delta,wrap(ps-self.cur_s)[order],pd[order])
            else:
                guess=shape*(.7 if side=='left' else -.7)
                t=np.clip(delta,0.,1.);blend=t*t*(3-2*t)
                guess=blend*guess+(1-blend)*(self.cur_d+slope*delta)
            xy_guess = self.converter.get_cartesian(ss,guess)
            psi_guess = np.arctan2(np.gradient(xy_guess[1]),np.gradient(xy_guess[0]))
            # Linearize the full rectangle's corner envelope. The exact
            # oriented-polygon distance check below remains authoritative.
            body_s,body_d=[],[]
            for dx,dy in checker.body_corners:
                cx=xy_guess[0]+dx*np.cos(psi_guess)-dy*np.sin(psi_guess)
                cy=xy_guess[1]+dx*np.sin(psi_guess)+dy*np.cos(psi_guess)
                cs,cd=self.converter.get_frenet(cx,cy)
                body_s.append(wrap(np.asarray(cs)-ss));body_d.append(np.asarray(cd)-guess)
            s_low,s_high=np.min(body_s,axis=0),np.max(body_s,axis=0)
            d_low,d_high=np.min(body_d,axis=0),np.max(body_d,axis=0)
            footprint_radius = .10+GEOMETRY_UNCERTAINTY
            oriented_low,oriented_high=self._oriented_wall_band(ss,guess,psi_guess,
                None if checker.motion_extent else ((ss+np.array(body_s))%self.gb_max_s,np.array(body_d)))
            low, high = oriented_low+.005,oriented_high-.005
            low[0],high[0]=oriented_low[0],oriented_high[0]
            rounded_masks = [];obstacle_masks=[]
            for obs, mask in masks:
                half_extent = (obs.s_end-obs.s_start) % self.gb_max_s/2
                pass_left = (obs.d_left < -clearance or
                             (obs.d_right < clearance and side == 'left'))
                if topology is not None and obs.id in topology:pass_left=topology[obs.id]
                polygon=getattr(self,'_active_shape_polygons',{}).get(obs.id)
                if polygon is not None:
                    base_xy=self.converter.get_cartesian(ss,np.zeros(n)).T
                    normal=self.converter.get_cartesian(ss,np.ones(n)).T-base_xy
                    dl,du,mask=forbidden_lateral_band(base_xy,normal,psi_guess,checker.vehicle_length,checker.vehicle_width,
                                                     polygon,.10+GEOMETRY_UNCERTAINTY,center_offset=checker.body_center_offset)
                    obstacle_masks.append(mask)
                    if pass_left:low[mask]=np.maximum(low[mask],du[mask]+.005)
                    else:high[mask]=np.minimum(high[mask],dl[mask]-.005)
                    continue
                distance=wrap(obs.s_center-ss)
                gap=np.maximum(np.where(distance>=0.,distance-s_high,-distance+s_low)
                               -half_extent-DEPTH_UNCERTAINTY,0.)
                mask=gap<footprint_radius
                lateral=np.sqrt(np.maximum(footprint_radius**2-gap**2,0.))
                rounded_masks.append((obs,mask,lateral,d_low,d_high))
                obstacle_masks.append(mask)
                if pass_left:
                    low[mask]=np.maximum(low[mask],obs.d_left+lateral[mask]-d_low[mask]+.005)
                else:
                    high[mask]=np.minimum(high[mask],obs.d_right-lateral[mask]-d_high[mask]-.005)
            # Raceline joins at both ends, with zero slope and curvature.
            if observation_end is None:
                for j in [n-3,n-2,n-1]:
                    low[j], high[j] = max(low[j],0.), min(high[j],0.)
            start_value=self.cur_d+slope*delta[0]
            low[0],high[0]=max(low[0],start_value),min(high[0],start_value)
            for j, value in zip(near,anchor):
                if j < n-3:
                    low[j], high[j] = max(low[j],value), min(high[j],value)
            if np.any(low > high):
                bad = np.flatnonzero(low > high)
                self._variable_solver_events.append({'side':side,'reason':'empty_band',
                    'points':[(float(ss[j]),float(low[j]),float(high[j])) for j in bad[:5]]})
                continue
            solver = osqp.OSQP()
            # Leave room for tracking error inside the feasible band. This
            # is a soft preference, not a reduction of any hard clearance.
            band_margin=np.minimum(getattr(self,'corridor_tracking_reserve',.08),np.maximum((high-low)/2.,0.))
            comfort_reference=np.clip(np.zeros(n),low+band_margin,high-band_margin)
            obstacle_mask=np.logical_or.reduce(obstacle_masks) if obstacle_masks else np.zeros(n,dtype=bool)
            comfort_weight=float(getattr(self,'_corridor_comfort_weight',1000.))*(obstacle_mask & ((low>0.) | (high<0.)))
            side_p=p+2*sparse.diags(np.r_[comfort_weight,np.zeros(2*n)])
            side_q=np.r_[-2*(weights*reference+comfort_weight*comfort_reference)/100.,np.zeros(2*n)]
            lower=np.r_[low,np.full(n,-.8),np.full(n,-1.5),np.zeros(2*(n-1))]
            upper=np.r_[high,np.full(n,.8),np.full(n,1.5),np.zeros(2*(n-1))]
            for j,value in [(n,slope),(2*n-1,0.),(3*n-1,0.)]:
                lower[j]=upper[j]=value
            side_constraint=constraint
            if np.any(band_margin>0.):
                # A tracking reserve is also needed before the obstacle,
                # where a curved approach can otherwise hug a narrow wall.
                # One nonnegative slack per sample penalizes distance
                # outside the inner band. All original hard bounds remain;
                # impossible soft reserves cannot close a feasible corridor.
                side_p=sparse.block_diag([side_p,2000.*eye],format='csc')
                side_q=np.r_[side_q,np.zeros(n)]
                state_zeros=sparse.csc_matrix((n,2*n))
                side_constraint=sparse.vstack([
                    sparse.block_diag([constraint,eye],format='csc'),
                    sparse.hstack([eye,state_zeros,-eye]),
                    sparse.hstack([-eye,state_zeros,-eye])],format='csc')
                lower=np.r_[lower,np.zeros(n),np.full(2*n,-np.inf)]
                upper=np.r_[upper,np.full(n,np.inf),high-band_margin,-low-band_margin]
            solver.setup(P=sparse.triu(side_p/100.,format='csc'), q=side_q,
                         A=side_constraint, l=lower,u=upper,
                         verbose=False, eps_abs=.0025,eps_rel=0.,max_iter=6000,
                         polishing=True,check_dualgap=False)
            solved = solver.solve()
            self._variable_solver_events.append({'side':side,'status':solved.info.status,
                'iterations':int(solved.info.iter),'ms':float(solved.info.run_time*1000),
                'primal_residual':float(solved.info.prim_res),'dual_residual':float(solved.info.dual_res)})
            if solved.info.status_val not in (1,2) or solved.x is None:
                continue
            ds = np.asarray(solved.x[:n])
            next_guesses[side]=ds
            if (not np.isfinite(ds).all() or np.any(ds < road_lower-1e-6)
                    or np.any(ds > road_upper+1e-6)):
                self._variable_solver_events.append({'side':side,'reason':'post_wall',
                    'low':float(np.min(ds-road_lower)),'high':float(np.min(road_upper-ds))})
                continue
            if any(np.any(mask & (ds+shift_high+lateral > obs.d_right) &
                          (ds+shift_low-lateral < obs.d_left)) for obs,mask,lateral,shift_low,shift_high in rounded_masks):
                self._variable_solver_events.append({'side':side,'reason':'post_band'})
                continue
            xy = self.converter.get_cartesian(ss,ds)
            psi = np.arctan2(np.gradient(xy[1]),np.gradient(xy[0]))
            if not checker.clear(xy[:,delta>=-.02],psi[delta>=-.02],cluster):
                self._variable_solver_events.append({'side':side,'reason':'cartesian_footprint'})
                continue
            if not checker.clear_walls(xy[:,delta>=-.02],psi[delta>=-.02],self.gb_scaled_wpnts.wpnts,.03):
                self._variable_solver_events.append({'side':side,'reason':'cartesian_wall'})
                continue
            if not self._fitted_kinematic_check(xy[:,delta>=-.02],force=observation_end is not None):
                self._variable_solver_events.append({'side':side,'reason':'physical_curvature'})
                continue
            candidates.append(CorridorCandidate(side,ds,ss,indices,float(ds[np.argmax(np.abs(ds))]),topology,observation_end))
        if not candidates and next_guesses and refinement<2:
            events=self._variable_solver_events
            candidates=self._bounded_variable_corridor(profile,cluster,clearance,next_guesses,refinement+1,topology,False,observation_end)
            self._variable_solver_events=(events+self._variable_solver_events)[-60:]
        if not candidates and guesses is None and refinement==0 and previous is not None:
            # A rejected previous orientation can make its linearized band
            # empty even when a different orientation has a hard-valid path.
            # Retry once from pose-connected nominal guesses, while keeping
            # all obstacle memory and the previous path's soft reference.
            t=np.clip(delta,0.,1.);blend=t*t*(3-2*t)
            cold={side:blend*shape*(.7 if side=='left' else -.7)
                       +(1-blend)*(self.cur_d+slope*delta) for side in ['left','right']}
            events=self._variable_solver_events+[{'reason':'cold_retry_after_rejected_warm'}]
            candidates=self._bounded_variable_corridor(profile,cluster,clearance,cold,0,topology,False,observation_end)
            self._variable_solver_events=(events+self._variable_solver_events)[-60:]
        if not candidates and allow_mixed and guesses is None and refinement==0 and topology is None:
            candidates=self._search_fitted_topologies(profile,cluster,clearance,delta)
        return candidates

    # _search_fitted_topologies 함수는 이석규 담당
    def _search_fitted_topologies(self,profile,cluster,clearance,delta):
        wrap=lambda s:(s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2
        # Match the reuse support rule: a fully passed raw history box
        # cannot veto fitted future patterns. Keep the complete cluster
        # in the optimizer and every hard body/wall check below.
        boxes=[o for o in self._maneuver_boxes(cluster)
               if wrap(o.s_end-self.cur_s)>=-self._body_radius()-.13]
        if not 2<=len(boxes)<=4:return []
        boxes=sorted(boxes,key=lambda o:wrap(o.s_center-self.cur_s))
        patterns=passing_patterns(boxes,self.cur_s,self.cur_d,self.gb_max_s)
        previous=getattr(self,'_previous_corridor_topology',{})
        if previous in patterns:patterns=[previous]+[p for p in patterns if p!=previous]
        events=list(self._variable_solver_events)
        for pattern in patterns:
            self._topology_search_attempts=getattr(self,'_topology_search_attempts',0)+1
            knots=[0.];targets=[self.cur_d]
            margin=getattr(self,'vehicle_width',.31)/2+.10+GEOMETRY_UNCERTAINTY+.01
            for box in boxes:
                if wrap(box.s_end-self.cur_s)<-self._body_radius()-.13:continue
                station=float(wrap(box.s_center-self.cur_s))
                value=box.d_left+margin if pattern[box.id] else box.d_right-margin
                knots.extend([max(knots[-1]+.01,station-.4),max(knots[-1]+.02,station+.4)])
                targets.extend([value,value])
            if knots[-1]>=max(delta):continue
            knots.append(float(max(delta)));targets.append(0.)
            guess=np.interp(delta,knots,targets)
            guesses={side:guess for side in ['left','right']}
            candidates=self._bounded_variable_corridor(profile,cluster,clearance,guesses,0,pattern,False)
            events.extend([{'reason':'fitted_topology','pattern':pattern}]+self._variable_solver_events)
            if candidates:
                self._variable_solver_events=events[-60:];return candidates
        self._variable_solver_events=events[-60:]
        return []

    # _forward_wall_regulated_reference 함수는 이석규 담당
    def _forward_wall_regulated_reference(self,reference,ds,lower,upper,ss,max_speed):
        """Regulate the same future body poses that path admission validates.

        A retained reference can include already passed poses. Their old
        wall band cannot invalidate the car's checked future. Nonfinite data
        still stops the entire profile, even when behind the current pose.
        The following Cartesian backward pass bounds speeds before a future
        slow point without increasing any supplied reference.
        """
        reference,ds,lower,upper,ss=[np.asarray(x,dtype=float) for x in (reference,ds,lower,upper,ss)]
        stopped=np.zeros_like(reference)
        if (reference.ndim!=1 or not all(x.shape==reference.shape for x in (ds,lower,upper,ss))
                or not all(np.isfinite(x).all() for x in (reference,ds,lower,upper,ss))
                or not np.isfinite([self.cur_s,self.gb_max_s,max_speed]).all()
                or self.gb_max_s<=0 or max_speed<=0 or np.any(reference<0)):
            return stopped
        future=(ss-self.cur_s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2>=-.02
        if (not future.any() or np.any(lower[future]>upper[future])
                or np.any(ds[future]<lower[future]-1e-6) or np.any(ds[future]>upper[future]+1e-6)):
            return stopped
        result=reference.copy()
        result[future]=self._wall_regulated_reference(reference[future],ds[future],lower[future],upper[future],max_speed)
        return result

    # _wall_regulated_reference 함수는 이석규 담당
    @staticmethod
    def _wall_regulated_reference(reference,ds,lower,upper,max_speed):
        """RPP proximity regulation using reserve beyond the hard wall band.

        Tight passages get a positive lower speed; wide areas retain their
        reference. The subsequent backward envelope starts braking early.
        This never raises a lower reference or weakens the collision gate.
        """
        reference,ds,lower,upper=[np.asarray(x,dtype=float) for x in (reference,ds,lower,upper)]
        stopped=np.zeros_like(reference)
        if (not all(x.shape==reference.shape and np.isfinite(x).all() for x in (reference,ds,lower,upper))
                or not np.isfinite(max_speed) or max_speed<=0 or np.any(reference<0)
                or np.any(lower>upper) or np.any(ds<lower-1e-6) or np.any(ds>upper+1e-6)):
            return stopped
        reserve=np.maximum(np.minimum(ds-lower,upper-ds),0.)
        minimum=min(1.5,max_speed)
        limit=minimum+(max_speed-minimum)*np.clip(reserve/.20,0.,1.)
        return np.minimum(reference,limit)

    # _regulated_speed_profile 함수는 이석규 담당
    @staticmethod
    def _regulated_speed_profile(xy, reference, max_speed=1.0, lateral_accel=1.5, braking_accel=2.0):
        """RPP-inspired curve regulation plus a backward braking envelope.

        Use actual Cartesian path curvature, keep the scaled reference upper
        bound, and request zero on invalid geometry. This does not replace
        vehicle-width collision checks or claim the complete Nav2 algorithm.
        """
        n = len(reference)
        stopped = np.zeros(n, dtype=float)
        if (n < 3 or xy.shape != (2, n) or not np.isfinite(xy).all()
                or not np.isfinite(reference).all() or np.any(reference < 0)
                or not np.isfinite([max_speed, lateral_accel, braking_accel]).all()
                or min(max_speed, lateral_accel, braking_accel) <= 0):
            return stopped, stopped.copy()
        distances = np.linalg.norm(np.diff(xy, axis=1), axis=0)
        if np.any(distances < 1e-6):
            return stopped, stopped.copy()
        arc = np.r_[0., np.cumsum(distances)]
        dx, dy = np.gradient(xy, arc, axis=1, edge_order=2)
        ddx, ddy = np.gradient(np.array([dx, dy]), arc, axis=1, edge_order=2)
        norm = np.hypot(dx, dy)
        if np.any(norm < 1e-6):
            return stopped, stopped.copy()
        curvature = (dx * ddy - dy * ddx) / norm**3
        limit = np.sqrt(lateral_accel / np.maximum(np.abs(curvature), 1e-6))
        speeds = np.minimum(np.minimum(reference, max_speed), limit)
        for i in range(n-2, -1, -1):
            speeds[i] = min(speeds[i], math.sqrt(speeds[i+1]**2 + 2 * braking_accel * distances[i]))
        return speeds, curvature

    # _feasible_apex_samples 함수는 이석규 담당
    @staticmethod
    def _feasible_apex_samples(profiles, clearance):
        """Find midpoint targets inside free intervals of d(s)=apex*shape(s)."""
        samples = set()
        for shape, _, _, lower, upper, masks in profiles:
            moving = shape > 1e-8
            if np.any((lower[~moving] > 0) | (upper[~moving] < 0)):
                continue
            lo = float(np.max(lower[moving] / shape[moving]))
            hi = float(np.min(upper[moving] / shape[moving]))
            if hi - lo < 1e-6:
                continue
            forbidden, impossible = [], False
            for obs, near in masks:
                if np.any(near & ~moving) and obs.d_right < clearance and obs.d_left > -clearance:
                    impossible = True
                    break
                values = shape[near & moving]
                forbidden.extend(zip((obs.d_right - clearance) / values,
                                     (obs.d_left + clearance) / values))
            if impossible:
                continue
            intervals = [(lo, hi)]
            for start, end in sorted(forbidden):
                remaining = []
                for left, right in intervals:
                    if end <= left or start >= right:
                        remaining.append((left, right))
                    else:
                        if start - left > 1e-6:
                            remaining.append((left, min(start, right)))
                        if right - end > 1e-6:
                            remaining.append((max(end, left), right))
                intervals = remaining
                if not intervals:
                    break
            samples.update((left + right) / 2 for left, right in intervals)
        return sorted(samples, key=abs)

    # _corridor_diagnostic 함수는 이석규 담당
    def _corridor_diagnostic(self, visible, cluster, rejected, candidates, fallback, started):
        """Keep cache and rejection evidence, which earlier stop captures lacked."""
        # boxes 함수는 이석규 담당
        def boxes(obstacles):
            return [{'id': int(o.id), 's': float(o.s_center), 'is_static': bool(o.is_static),
                     'start': float(o.s_start), 'end': float(o.s_end),
                     'right': float(o.d_right), 'left': float(o.d_left)}
                    for o in obstacles]
        self.last_diagnostic = {
            's': float(self.cur_s), 'd': float(self.cur_d),
            'visible': boxes(visible), 'cached': boxes(cluster),
            'measured_cached': boxes(getattr(self,'_measured_cluster',cluster)),
            'static_box_size_prior': float(getattr(self,'static_box_size_prior',0.)),
            'reference_reused': bool(getattr(self,'_reference_reused',False)),
            'reference_error_m': getattr(self,'_reference_error_m',None),
            'reference_refresh': getattr(self,'_reference_refresh_status',None),
            'corridor_tracking_reserve':float(getattr(self,'corridor_tracking_reserve',.08)),
            'uncovered_stop_ids':getattr(self,'_preview_stop_ids',[]),
            'checked_path_end_s':getattr(self,'_preview_end_s',None),
            'uncovered_stop_cycles':int(getattr(self,'_preview_stop_cycles',0)),
            'maneuver_ids': getattr(self, '_maneuver_ids', []),
            'rejected': rejected, 'feasible': len(candidates),
            'fallback_sampled': fallback,
            'feasible_offsets': [c[4] for c in candidates],
            'fitted_shape_ids': sorted(getattr(self,'_active_shape_polygons',{})),
            'passing_topology':getattr(self,'_previous_corridor_topology',{}),
            'topology_search_attempts':getattr(self,'_topology_search_attempts',0),
            'observation_prefix_end_s':getattr(self,'_observation_prefix_end_s',None),
            'calculation_ms': (time.perf_counter() - started) * 1000.0,
            'state_age_s': ((self.get_clock().now().nanoseconds-self._state_stamp_ns)*1e-9
                            if getattr(self,'_state_stamp_ns',0)>0 else None),
            'free_space_clear_events': getattr(self, '_free_clear_events', [])[-5:],
            'variable_solver': getattr(self, '_variable_solver_events', []),
        }
        now = time.monotonic()
        publisher = getattr(self, 'diagnostic_pub', None)
        if publisher is not None and now - getattr(self, '_last_diagnostic_time', 0.0) >= 1.0:
            publisher.publish(String(data=json.dumps(self.last_diagnostic)))
            self._last_diagnostic_time = now

    # _obs_filtering 함수 (수정: 이석규)
    def _obs_filtering(self, obstacles: ObstacleArray) -> List[Obstacle]:
        """Include boxes that may intersect a corridor, not only d=0 boxes."""
        from copy import deepcopy
        close_obs = []
        for measured in obstacles.obstacles:
            # Admit a static object only on a matched detection. Existing
            # encounter members remain in _active_cluster during occlusion.
            # Otherwise an old tracker memory can seed a new encounter.
            if measured.is_static and not measured.is_visible:
                continue
            if measured.d_right > 1.3 or measured.d_left < -1.3:
                continue
            # Prediction must not repeatedly move the stored ROS message.
            obs = self._predict_obs_movement(deepcopy(measured))
            gap = (obs.s_center - self.cur_s + self.gb_max_s / 2) % self.gb_max_s - self.gb_max_s / 2
            if -0.7 < gap < self.lookahead:
                close_obs.append(obs)
        return close_obs

    #################### VISUALIZATION FUNCTIONS####################
    def xyv_to_markers(self, x: float, y: float, v: float, mrks: MarkerArray) -> Marker:
        mrk = Marker()
        mrk.header.frame_id = "map"
        mrk.header.stamp = self.get_clock().now().to_msg()
        mrk.type = mrk.CYLINDER
        mrk.scale.x = 0.1
        mrk.scale.y = 0.1
        mrk.scale.z = float(v / self.gb_vmax)
        mrk.color.a = 1.0
        mrk.color.b = 0.75
        mrk.color.r = 0.75
        if self.from_bag:
            mrk.color.g = 0.75

        mrk.id = len(mrks.markers)
        mrk.pose.position.x = float(x)
        mrk.pose.position.y = float(y)
        mrk.pose.position.z = v / float(self.gb_vmax / 2)
        mrk.pose.orientation.w = 1.0

        return mrk

    def xy_to_point(self, x: float, y: float, opponent=True) -> Marker:
        mrk = Marker()
        mrk.header.frame_id = "map"
        mrk.header.stamp = self.get_clock().now().to_msg()
        mrk.type = mrk.SPHERE
        mrk.scale.x = 0.5
        mrk.scale.y = 0.5
        mrk.scale.z = 0.5
        mrk.color.a = 0.8
        mrk.color.b = 0.65
        mrk.color.r = 1.0 if opponent else 0.0
        mrk.color.g = 0.65

        mrk.pose.position.x = float(x)
        mrk.pose.position.y = float(y)
        mrk.pose.position.z = 0.01
        mrk.pose.orientation.w = 1.0

        return mrk

    def xyv_to_wpnts(self, s: float, d: float, x: float, y: float, v: float, wpnts: OTWpntArray) -> Wpnt:
        wpnt = Wpnt()
        wpnt.id = len(wpnts.wpnts)
        wpnt.x_m = float(x)
        wpnt.y_m = float(y)
        wpnt.s_m = float(s)
        wpnt.d_m = float(d)
        wpnt.vx_mps = float(v)
        return wpnt


def main(args=None):
    rclpy.init(args=args)
    spline_planner = ObstacleSpliner()
    rclpy.spin(spline_planner)
    spline_planner.destroy_node()
    rclpy.shutdown()
