"""Unified local planner: replaces state_machine + spline_planner with one MPC planner.

Every cycle, with or without obstacles, it builds the obstacle corridor and solves
the same path MPC, then publishes /local_waypoints (f110_msgs/WpntArray, 0.1 m spacing)
for the controller. There are no states and no /state topic.

Inputs : /global_waypoints, /global_waypoints_scaled, /perception/obstacles,
         /car_state/pose, /car_state/frenet/odom   (no ground truth topics)
Outputs: /local_waypoints, /local_waypoints/markers, /planner/el/corridor_markers
"""
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from f110_msgs.msg import ObstacleArray, Wpnt, WpntArray

from el_unified_planner.corridor import CorridorParams
from el_unified_planner.mpc import MpcParams
from el_unified_planner.obstacle_memory import ObstacleMemory
from el_unified_planner.planner_core import PlannerCore, PlannerParams, RawObstacle
from el_unified_planner.track import RefTrack


def yaw_from_quat(q):
    return float(np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


class UnifiedPlanner(Node):
    def __init__(self):
        super().__init__('el_unified_planner')
        P = PlannerParams()
        M, C = P.mpc, P.corridor
        decl = self.declare_parameter
        self.rate_hz = float(decl('rate_hz', 20.0).value)
        M.N = int(decl('mpc.N', M.N).value)
        M.ds = float(decl('mpc.ds', M.ds).value)
        for name in ('q_d', 'q_e', 'r_u', 'r_du', 'q_d_term', 'q_e_term',
                     'w_slack_lin', 'w_slack_quad', 'kappa_max'):
            setattr(M, name, float(decl('mpc.' + name, getattr(M, name)).value))
        for name in ('half_width', 'wall_margin', 'obs_margin', 'w_infeasible', 'w_dev',
                     'w_swing', 'w_switch', 'commit_dist', 'min_runup'):
            setattr(C, name, float(decl('corridor.' + name, getattr(C, name)).value))
        for name in ('front_margin', 'rear_margin', 'v_avoid', 'a_lat_max', 'a_brake',
                     'v_min', 'v_tight', 'tight_width'):
            setattr(P, name, float(decl(name, getattr(P, name)).value))
        self.params = P

        self.core = None
        self.gb_msg = None
        self.gb_scaled_msg = None
        self.cur_s = self.cur_d = None
        self.yaw = None
        self.obstacles = []
        self.solve_ms = []
        self.n_cycles = 0
        self.max_det = self.max_mem = 0
        self.last_n_mem = 0
        self.obs_memory = None

        self.create_subscription(WpntArray, '/global_waypoints', self.gb_cb, 10)
        self.create_subscription(WpntArray, '/global_waypoints_scaled', self.gb_scaled_cb, 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles', self.obs_cb, 10)
        self.create_subscription(PoseStamped, '/car_state/pose', self.pose_cb, 10)
        self.create_subscription(Odometry, '/car_state/frenet/odom', self.frenet_cb, 10)

        self.wpnt_pub = self.create_publisher(WpntArray, '/local_waypoints', 10)
        self.mrk_pub = self.create_publisher(MarkerArray, '/local_waypoints/markers', 10)
        self.corr_pub = self.create_publisher(MarkerArray, '/planner/el/corridor_markers', 10)

        self.create_timer(1.0 / self.rate_hz, self.loop)
        self.get_logger().info(
            f'el_unified_planner: rate {self.rate_hz:.1f} Hz, horizon {M.N} x {M.ds:.2f} m')

    # ---------------- callbacks ----------------
    def gb_cb(self, msg: WpntArray):
        if len(msg.wpnts) < 10:
            return
        if self.gb_msg is not None and len(msg.wpnts) == len(self.gb_msg.wpnts):
            return  # same raceline, keep the existing solver
        self.gb_msg = msg
        w = msg.wpnts
        track = RefTrack([p.s_m for p in w], [p.x_m for p in w], [p.y_m for p in w],
                         [p.d_left for p in w], [p.d_right for p in w])
        self.core = PlannerCore(track, self.params)
        self.obs_memory = ObstacleMemory(track.length)
        if self.gb_scaled_msg is not None:
            self._set_speed(self.gb_scaled_msg)
        self.get_logger().info(f'raceline received: {len(w)} points, length {track.length:.2f} m')

    def gb_scaled_cb(self, msg: WpntArray):
        self.gb_scaled_msg = msg
        if self.core is not None:
            self._set_speed(msg)

    def _set_speed(self, msg):
        w = msg.wpnts
        self.core.track.set_speed([p.s_m for p in w], [p.vx_mps for p in w])

    def obs_cb(self, msg: ObstacleArray):
        self.obstacles = [RawObstacle(o.s_start, o.s_end, o.s_center, o.d_left, o.d_right,
                                      o.d_center, o.size) for o in msg.obstacles]

    def pose_cb(self, msg: PoseStamped):
        self.yaw = yaw_from_quat(msg.pose.orientation)

    def frenet_cb(self, msg: Odometry):
        self.cur_s = msg.pose.pose.position.x
        self.cur_d = msg.pose.pose.position.y

    # ---------------- main loop ----------------
    def loop(self):
        if self.core is None or not self.core.track.has_speed or self.cur_s is None \
                or self.yaw is None:
            self.get_logger().info('waiting for raceline / scaled raceline / car state',
                                   throttle_duration_sec=1.0)
            return
        detections = list(self.obstacles)
        now = self.get_clock().now().nanoseconds * 1e-9
        remembered = self.obs_memory.update(detections, self.cur_s, now)
        out = self.core.plan(self.cur_s, self.cur_d, self.yaw, remembered)
        self.publish(out)
        self.max_det = max(self.max_det, len(detections))
        self.max_mem = max(self.max_mem, len(remembered))
        for s_abs, old, new in self.core.memory.switches:
            self.get_logger().warn(
                f'[side switch] obstacle at s={s_abs:.2f}: {"LR"[old]} -> {"LR"[new]} '
                f'(car s={self.cur_s:.2f}, d={self.cur_d:.2f})')
        if len(remembered) != self.last_n_mem:
            desc = ', '.join(f's={o.s_center:.2f} d={o.d_center:.2f}' for o in remembered) or '-'
            self.get_logger().info(
                f'[obstacles] {len(remembered)} remembered ({len(detections)} on topic): {desc}')
            self.last_n_mem = len(remembered)

        self.solve_ms.append(out['solve_ms'])
        self.n_cycles += 1
        if not out['ok']:
            self.get_logger().warn(f'MPC not solved [{out["status"]}], published fallback path',
                                   throttle_duration_sec=0.5)
        if self.n_cycles % int(2 * self.rate_hz) == 0:
            arr = np.array(self.solve_ms)
            sides = ''.join('LR'[sd] for sd in out['sides']) or '-'
            self.get_logger().info(
                f'[timing] plan mean {arr.mean():.1f} ms, max {arr.max():.1f} ms '
                f'(period {1000.0 / self.rate_hz:.0f} ms) | detected(max) {self.max_det} '
                f'remembered(max) {self.max_mem} in-horizon {len(out["obstacles"])} '
                f'sides {sides} | max slack {out["max_slack"]:.3f} m')
            self.solve_ms = []
            self.max_det = self.max_mem = 0

    def publish(self, out):
        stamp = self.get_clock().now().to_msg()
        msg = WpntArray()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'
        vmax = max(float(np.max(out['v'])), 1e-3)
        mrks = MarkerArray()
        # the number of path points changes between cycles: clear old spheres first,
        # otherwise markers with higher ids from earlier cycles stay in RViz
        clear = Marker()
        clear.header.frame_id = 'map'
        clear.header.stamp = stamp
        clear.action = Marker.DELETEALL
        mrks.markers.append(clear)
        for i in range(len(out['x'])):
            w = Wpnt()
            w.id = i
            w.s_m = float(out['s'][i])
            w.d_m = float(out['d'][i])
            w.x_m = float(out['x'][i])
            w.y_m = float(out['y'][i])
            w.d_left = float(out['d_left'][i])
            w.d_right = float(out['d_right'][i])
            w.psi_rad = float(out['psi'][i])
            w.kappa_radpm = float(out['kappa'][i])
            w.vx_mps = float(out['v'][i])
            w.ax_mps2 = 0.0
            msg.wpnts.append(w)

            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.type = Marker.SPHERE
            m.id = i
            m.scale.x = m.scale.y = m.scale.z = 0.1
            m.color.a = 1.0
            m.color.g = 1.0
            m.pose.position.x = w.x_m
            m.pose.position.y = w.y_m
            m.pose.position.z = w.vx_mps / vmax
            m.pose.orientation.w = 1.0
            mrks.markers.append(m)
        self.wpnt_pub.publish(msg)
        self.mrk_pub.publish(mrks)
        self.publish_corridor(out['corridor'], stamp)

    def publish_corridor(self, corridor, stamp):
        s_abs, lower, upper = corridor
        tr = self.core.track
        arr = MarkerArray()
        for mid, bound in ((0, lower), (1, upper)):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.type = Marker.LINE_STRIP
            m.id = mid
            m.scale.x = 0.03
            m.color.a = 1.0
            m.color.r = 1.0
            m.color.b = 1.0 if mid else 0.0
            m.pose.orientation.w = 1.0
            x, y = tr.to_cartesian(s_abs, bound)
            m.points = [Point(x=float(a), y=float(b), z=0.0) for a, b in zip(x, y)]
            arr.markers.append(m)
        self.corr_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = UnifiedPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
