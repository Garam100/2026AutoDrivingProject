#!/usr/bin/env python3
"""Self-contained obstacle-avoiding racer for the F1TENTH gym (simulation only).

Pipeline per control tick (40 Hz):
  1. lidar points -> map frame (TF) -> Frenet (raceline KD-tree)
  2. in-track points + "shadow" behind each hit (boxes are 0.30 m) kept as a short
     memory of static obstacles (cleared when the lap counter changes)
  3. Frenet lattice: quintic lateral transitions to many target offsets, checked
     with a 3-circle car footprint against obstacle points and track bounds
  4. lowest-cost collision-free path -> pure pursuit steering, speed from the
     raceline profile limited by path curvature, clearance and braking distance

Approach follows the classic Frenet optimal-trajectory / lattice idea
(Werling et al. 2010; PythonRobotics FrenetOptimalTrajectory) in a reduced,
static-obstacle form. Written for this project; no third-party code copied.
"""
import json, math, time, heapq
from collections import deque
import numpy as np
from scipy.spatial import cKDTree
import rclpy
import rclpy.duration
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32
from ackermann_msgs.msg import AckermannDriveStamped
import tf2_ros
import os, sys

from lattice_planner.hafast import hybrid_astar as _hafast
try:
    from frenet_conversion.square_fit import fit_visible_square  # team library: known-side L-shape fit
except Exception:
    fit_visible_square = None

WHEELBASE = 0.3302
MAX_STEER = 0.4189
HALF_W = 0.155            # simulator body 0.31 x 0.58
# The simulator flags a collision with an iTTC test around the lidar origin (0.27 m ahead of the
# car centre): half-length 0.165 m (half wheelbase) and half-width 0.155 m, checked only on beams
# in the direction of motion. Cover that box plus a small speed allowance at the front.
CIRCLE_OFFS = np.array([0.0, 0.1, 0.2, 0.3])   # front reach 0.30 + 0.163 = 0.46 m
CIRCLE_R = math.hypot(0.05, HALF_W)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LatticePP(Node):
    def __init__(self):
        super().__init__('lattice_pp')
        # dynamic typing: an override like start_delay:=-1 arrives as an int; the values are converted below
        p = lambda name, default: self.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True))
        self.wp_file = p('waypoints_file', '').value
        self.speed_scale = float(p('speed_scale', 0.9).value)
        self.obs_margin = float(p('obs_margin', 0.025).value)
        self.box_side = float(p('box_side', 0.30).value)
        self.use_tf_scan = bool(p('use_tf_scan', False).value)
        self.kappa_max = float(p('kappa_max', 1.34).value)
        self.second_targets = [float(x) for x in p('second_targets', [0.0]).value]
        self.escape = False
        self.use_scan_match = bool(p('use_scan_match', False).value)
        self.match_fail = 0
        self.ha_budget = float(p('ha_budget', 0.4).value)
        self.ha_goal = float(p('ha_goal', 3.5).value)
        self.match_prior = float(p('match_prior', 20.0).value)
        self.ha_margin = float(p('ha_margin', 0.02).value)
        self.ha_margin_safe = float(p('ha_margin_safe', 0.06).value)
        self.ha_lookahead = float(p('ha_lookahead', 0.3).value)
        self.ha_guard_clear = float(p('ha_guard_clear', 0.02).value)
        self.ha_guard_drop = float(p('ha_guard_drop', 0.05).value)
        self.esc_margin = float(p('esc_margin', 0.02).value)
        self.escape_move = float(p('escape_move', 0.6).value)
        self.escape_hold = float(p('escape_hold', 4.0).value)
        self.ha_speed = float(p('ha_speed', 1.0).value)
        self.a_plan = float(p('a_plan', 1000.0).value)
        self.gate_margin = float(p('gate_margin', 0.08).value)
        self.margin_gain_wall = float(p('margin_gain_wall', 0.015).value)
        self.margin_gain_obs = float(p('margin_gain_obs', 0.01).value)
        self.max_pose_gap = float(p('max_pose_gap', 0.02).value)
        self.sync_scan = bool(p('sync_scan', True).value)   # project only scans the localisation has covered
        self.max_cluster = float(p('max_cluster', 0.6).value)
        self.near_wall_split = float(p('near_wall_split', 0.15).value)
        self.a_vis = float(p('a_vis', 4.0).value)        # decel assumed for unseen space
        self.vis_reserve = float(p('vis_reserve', 1.5).value)
        self.v_tight0 = float(p('v_tight0', 1.0).value)
        self.v_tight_gain = float(p('v_tight_gain', 15.0).value)
        self.wall_margin = float(p('wall_margin', 0.04).value)
        self.a_lat = float(p('a_lat', 9.0).value)
        self.a_brake = float(p('a_brake', 7.0).value)
        self.memory_s = float(p('memory_s', 3.0).value)
        self.la_gain = float(p('lookahead_gain', 0.18).value)
        self.la_min = float(p('lookahead_min', 0.5).value)
        self.w_dev = float(p('w_dev', 2.0).value)
        self.w_cons = float(p('w_cons', 0.5).value)
        self.w_clear = float(p('w_clear', 0.6).value)
        self.trace_file = str(p('trace_file', '').value)   # '' = off
        # start gate: hold still until the race manager runs (its lap counter has a publisher), then
        # start_delay more seconds for the first obstacle layout (candidate generation takes ~8 s).
        # A negative start_delay disables the gate.
        self.start_delay = float(p('start_delay', 10.0).value)
        self.mppi = bool(p('mppi', True).value)
        self.mppi_k = int(p('mppi_k', 128).value)            # samples
        self.mppi_t = int(p('mppi_t', 12).value)             # steps of 0.05 s
        self.mppi_alat = float(p('mppi_alat', 9.5).value)    # lateral acceleration limit in the rollouts
        self.mppi_vmin = float(p('mppi_vmin', 1.5).value)
        self._rng = np.random.default_rng(0)
        self._rm_seen = None
        self._load_waypoints()
        self.pose = None; self.v = 0.0; self.scan = None
        self.mem_pts = np.zeros((0, 2)); self.mem_t = np.zeros(0)
        self.prev_target = 0.0
        self.tf_buffer = tf2_ros.Buffer(); self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=True)
        sens = ReentrantCallbackGroup()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        # pose: particle filter estimate; speed: EKF odometry (wheel odometry + IMU). No ground truth is used.
        self.create_subscription(PoseStamped, '/pf/viz/inferred_pose', self.pf_cb, qos, callback_group=sens)
        self.create_subscription(Odometry, '/early_fusion/odom', self.speed_cb, qos, callback_group=sens)
        self.laser_off = None  # base -> laser static offset (x, y, yaw)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos, callback_group=sens)
        self.create_subscription(Int32, '/sim/lap_count', self.lap_cb, 10, callback_group=sens)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.create_timer(1.0 / 30.0, self.tick, callback_group=MutuallyExclusiveCallbackGroup())
        self.stats = {'ticks': 0, 'no_path': 0, 'ms': 0.0}
        self.create_timer(1.0, self.report, callback_group=MutuallyExclusiveCallbackGroup())

    # ---------- data ----------
    def _load_waypoints(self):
        w = json.load(open(self.wp_file))['global_traj_wpnts_iqp']['wpnts']
        if abs(w[-1]['x_m'] - w[0]['x_m']) < 1e-3 and abs(w[-1]['y_m'] - w[0]['y_m']) < 1e-3:
            w = w[:-1]
        self.X = np.array([[q['x_m'], q['y_m']] for q in w])
        self.S = np.array([q['s_m'] for q in w])
        self.L = float(w[-1]['s_m'] + math.hypot(w[0]['x_m'] - w[-1]['x_m'], w[0]['y_m'] - w[-1]['y_m']))
        self.PSI = np.array([q['psi_rad'] for q in w])
        self.VX = np.array([q['vx_mps'] for q in w])
        self.N = np.stack([-np.sin(self.PSI), np.cos(self.PSI)], axis=1)
        # track bounds measured on the occupancy map (the raceline file's d_left/d_right
        # are optimizer limits and are much narrower than the real track in hairpins)
        # raceline-file bounds: the race manager only places boxes inside them (minus its wall margin)
        self.DLwp = np.array([q['d_left'] for q in w]); self.DRwp = np.array([q['d_right'] for q in w])
        self.DL, self.DR = self._map_bounds(self.DLwp, self.DRwp)
        self.T = np.stack([np.cos(self.PSI), np.sin(self.PSI)], axis=1)
        self.ds_wp = self.L / len(self.S)
        self.tree = cKDTree(self.X)

    def _map_bounds(self, dl0, dr0):
        import os, yaml
        from PIL import Image
        folder = os.path.dirname(self.wp_file)
        ymls = [f for f in os.listdir(folder) if f.endswith('.yaml') and 'speed' not in f]
        try:
            meta = yaml.safe_load(open(os.path.join(folder, ymls[0])))
            img = np.array(Image.open(os.path.join(folder, meta['image'])).convert('L'))
        except Exception as e:
            self.get_logger().warn(f'map bounds unavailable ({e}); using waypoint bounds')
            return dl0, dr0
        res = meta['resolution']; ox, oy = meta['origin'][:2]; H, W = img.shape
        occ = img < 128 if not meta.get('negate', 0) else img >= 128
        def free_dist(x, y, nx, ny):
            d = np.zeros(len(x)); active = np.ones(len(x), bool)
            for step in np.arange(0.0, 4.0, res / 2):
                px = x + nx * step; py = y + ny * step
                c = ((px - ox) / res).astype(int); r = H - 1 - ((py - oy) / res).astype(int)
                inside = (r >= 0) & (r < H) & (c >= 0) & (c < W)
                hit = ~inside | occ[np.clip(r, 0, H - 1), np.clip(c, 0, W - 1)]
                newly = active & hit
                d[newly] = step; active &= ~hit
                if not active.any(): break
            d[active] = 4.0
            return d
        from scipy.ndimage import distance_transform_edt
        self.wall_edt = distance_transform_edt(~occ) * res   # metres to the nearest occupied map cell
        # signed distance (free > 0, inside walls < 0) so hits are pulled onto wall surfaces from both sides
        self.sdf = self.wall_edt - distance_transform_edt(occ) * res
        gy, gx = np.gradient(self.sdf)
        self.edt_gx, self.edt_gy = gx / res, -gy / res          # d(sdf)/dx, d(sdf)/dy in map axes (rows go -y)
        self.map_meta = (res, ox, oy, H, W)
        x, y = self.X[:, 0], self.X[:, 1]
        dl = free_dist(x, y, self.N[:, 0], self.N[:, 1])
        dr = free_dist(x, y, -self.N[:, 0], -self.N[:, 1])
        self.get_logger().info(f'map bounds: left {dl.min():.2f}-{dl.max():.2f} right {dr.min():.2f}-{dr.max():.2f} '
                               f'(waypoint file left {dl0.min():.2f}-{dl0.max():.2f})')
        return dl, dr

    def wall_dist(self, xy):
        if getattr(self, 'wall_edt', None) is None:
            return np.full(len(xy), 9.0)
        res, ox, oy, H, W = self.map_meta
        c = np.clip(((xy[:, 0] - ox) / res).astype(int), 0, W - 1)
        r = np.clip(H - 1 - ((xy[:, 1] - oy) / res).astype(int), 0, H - 1)
        return self.wall_edt[r, c]

    def visible_length(self, path, sensor):
        """Arc length along the path that the lidar can see before a mapped wall occludes it."""
        if getattr(self, 'wall_edt', None) is None or len(path) < 2:
            return 99.0
        seg = np.hypot(*np.diff(path, axis=0).T)
        arc = np.r_[0.0, np.cumsum(seg)]
        k = np.arange(1, 25) / 25.0
        for j in range(1, len(path)):
            ray = sensor[None, :] + (path[j] - sensor)[None, :] * k[:, None]
            if np.any(self.wall_dist(ray) < 0.03):
                return float(arc[j - 1])
        return float(arc[-1]) + 3.0

    def edt_lookup(self, xy):
        res, ox, oy, H, W = self.map_meta
        c = np.clip(((xy[:, 0] - ox) / res).astype(int), 0, W - 1)
        r = np.clip(H - 1 - ((xy[:, 1] - oy) / res).astype(int), 0, H - 1)
        return self.sdf[r, c], self.edt_gx[r, c], self.edt_gy[r, c]

    def scan_match(self, pose, rl, al, lx, ly, lyaw):
        """Refine (x, y, yaw) so lidar hits fall on mapped walls (Gauss-Newton on the distance map).

        rl, al: ranges and beam angles in the laser frame. Hits farther than 0.25 m from any wall
        (obstacles, outliers) are ignored. Returns the refined pose and the inlier fraction.
        """
        x, y, yaw = pose
        x0p, y0p, yaw0p = pose
        sel = slice(None, None, 3)
        rl, al = rl[sel], al[sel]
        px_l = lx + rl * np.cos(al + lyaw); py_l = ly + rl * np.sin(al + lyaw)   # points in base frame
        inl = 0.0
        for _ in range(6):
            c, s = math.cos(yaw), math.sin(yaw)
            mx = x + c * px_l - s * py_l; my = y + s * px_l + c * py_l
            d, gx, gy = self.edt_lookup(np.stack([mx, my], axis=1))
            m = np.abs(d) < 0.25
            inl = float(m.mean()) if len(m) else 0.0
            if m.sum() < 30:
                break
            dmx_dth = -s * px_l - c * py_l; dmy_dth = c * px_l - s * py_l
            J = np.stack([gx, gy, gx * dmx_dth + gy * dmy_dth], axis=1)[m]
            r = d[m]
            lam = self.match_prior
            A = J.T @ J + np.diag([lam, lam, 4 * lam])
            b = -J.T @ r - np.array([lam * (x - x0p), lam * (y - y0p), 4 * lam * (yaw - yaw0p)])
            dx = np.linalg.solve(A, b)
            dx = np.clip(dx, [-0.1, -0.1, -0.05], [0.1, 0.1, 0.05])
            x, y, yaw = x + dx[0], y + dx[1], yaw + dx[2]
            if abs(dx[0]) + abs(dx[1]) < 0.002 and abs(dx[2]) < 0.002:
                break
        x0, y0, yaw0 = pose
        if math.hypot(x - x0, y - y0) > 0.3 or abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))) > 0.15:
            return pose, 0.0          # implausible jump: keep the localisation estimate
        return (x, y, yaw), inl

    def inlier_frac(self, pose, rl, al, lx, ly, lyaw):
        x, y, yaw = pose
        rl, al = rl[::4], al[::4]
        px_l = lx + rl * np.cos(al + lyaw); py_l = ly + rl * np.sin(al + lyaw)
        c, s = math.cos(yaw), math.sin(yaw)
        d, _, _ = self.edt_lookup(np.stack([x + c * px_l - s * py_l, y + s * px_l + c * py_l], axis=1))
        return float(np.mean(np.abs(d) < 0.1)) if len(d) else 0.0

    def relocalise(self, guess, rl, al, lx, ly, lyaw):
        """Local multi-start search around the guess, then Gauss-Newton from the best start."""
        best, best_f = guess, -1.0
        for dx in (-0.3, 0.0, 0.3):
            for dy in (-0.3, 0.0, 0.3):
                for dth in (-0.15, 0.0, 0.15):
                    g = (guess[0] + dx, guess[1] + dy, guess[2] + dth)
                    f = self.inlier_frac(g, rl, al, lx, ly, lyaw)
                    if f > best_f:
                        best, best_f = g, f
        pose, inl = self.scan_match(best, rl, al, lx, ly, lyaw)
        return pose, inl

    def idx_of_s(self, s):
        return (np.round(np.asarray(s) % self.L / self.ds_wp).astype(int)) % len(self.S)

    def frenet(self, pts):
        _, i = self.tree.query(pts)
        rel = pts - self.X[i]
        d = np.sum(rel * self.N[i], axis=1)
        s = (self.S[i] + np.sum(rel * self.T[i], axis=1)) % self.L
        return s, d, i

    def cart(self, s, d):
        s = np.asarray(s) % self.L
        i0 = np.floor(s / self.ds_wp).astype(int) % len(self.S); i1 = (i0 + 1) % len(self.S)
        f = (s - i0 * self.ds_wp) / self.ds_wp
        base = self.X[i0] * (1 - f)[:, None] + self.X[i1] * f[:, None]
        n = self.N[i0] * (1 - f)[:, None] + self.N[i1] * f[:, None]
        return base + n * np.asarray(d)[:, None]

    def _push_pose(self, stamp, x, y, yaw):
        if not hasattr(self, 'pose_hist'):
            self.pose_hist = deque(maxlen=400)
        self.pose_hist.append((stamp.sec + stamp.nanosec * 1e-9, x, y, yaw))

    def pose_gap(self, ts):
        """Time from the scan stamp to the nearest pose sample (large -> interpolation unreliable)."""
        h = list(getattr(self, "pose_hist", []))   # copy: callbacks may append concurrently
        if not h:
            return 9.0
        times = np.array([p[0] for p in h])
        j = int(np.searchsorted(times, ts))
        if 0 < j < len(h):
            return 0.0 if times[j] - times[j - 1] < 0.05 else min(ts - times[j - 1], times[j] - ts)
        return float(np.min(np.abs(times - ts)))

    def pose_at(self, ts):
        """Pose interpolated at a sensor timestamp (scan and pose arrive asynchronously)."""
        h = list(getattr(self, "pose_hist", []))
        if not h:
            return self.pose
        times = np.array([p[0] for p in h])
        j = int(np.searchsorted(times, ts))
        if j <= 0:
            return h[0][1:]
        if j >= len(h):
            last = h[-1]
            dt = min(0.15, ts - last[0])
            if len(h) >= 2 and dt > 0:
                prev = h[-2]
                span = max(last[0] - prev[0], 1e-3)
                vx, vy = (last[1] - prev[1]) / span, (last[2] - prev[2]) / span
                wz = math.atan2(math.sin(last[3] - prev[3]), math.cos(last[3] - prev[3])) / span
                return (last[1] + vx * dt, last[2] + vy * dt, last[3] + wz * dt)
            return last[1:]
        a, b = h[j - 1], h[j]
        f = (ts - a[0]) / max(b[0] - a[0], 1e-6)
        dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * dyaw)

    def pf_cb(self, m):
        q = m.pose.orientation
        self.pose_meas = (m.pose.position.x, m.pose.position.y, yaw_of(q))
        self.pose_meas_t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.pose = self.pose_meas
        self._push_pose(m.header.stamp, *self.pose_meas)
        self.pose_frame = m.header.frame_id

    def speed_cb(self, m):
        self.v = m.twist.twist.linear.x
        self.wz = m.twist.twist.angular.z

    def propagate(self, pose, t_from, t_to):
        dt = min(max(t_to - t_from, 0.0), 0.3)
        x, y, yaw = pose
        v, wz = self.v, getattr(self, 'wz', 0.0)
        n = 5
        for _ in range(n):
            ym = yaw + 0.5 * wz * dt / n
            x += v * math.cos(ym) * dt / n; y += v * math.sin(ym) * dt / n
            yaw += wz * dt / n
        return (x, y, yaw)

    def predicted_pose(self):
        """Localisation output is ~0.1 s old: integrate odometry (speed, yaw rate) up to now."""
        pm = getattr(self, 'pose_meas', None)
        if pm is None:
            return self.pose
        now = self.get_clock().now().nanoseconds * 1e-9
        t0 = self.pose_meas_t
        mt = getattr(self, 'matched', None)
        if mt is not None and self.match_fail < 150:
            t0, pm = mt[0], mt[1:]
        dt = min(max(now - t0, 0.0), 0.3)
        x, y, yaw = pm
        v, wz = self.v, getattr(self, 'wz', 0.0)
        n = 5
        for _ in range(n):
            yaw_mid = yaw + 0.5 * wz * dt / n
            x += v * math.cos(yaw_mid) * dt / n; y += v * math.sin(yaw_mid) * dt / n
            yaw += wz * dt / n
        self.pred_dt = dt
        return (x, y, yaw)

    def scan_cb(self, m):
        self.scan = m
        if not hasattr(self, 'scan_q'):
            self.scan_q = deque(maxlen=12)
        self.scan_q.append(m)

    def scan_with_pose(self):
        """Newest scan that the localisation has already covered (pose sample at or after its stamp).
        The particle filter stamps each estimate with the scan it fitted, so these scans get an exact pose;
        newer scans wait one or two filter updates (~25 ms) instead of being projected with an extrapolation."""
        q = list(getattr(self, 'scan_q', []))
        h = getattr(self, 'pose_hist', None)
        if not q or not h:
            return self.scan
        tmax = h[-1][0]
        for m in reversed(q):
            if m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 <= tmax + 0.002:
                return m
        return None

    def track_scan(self, m):
        # localisation tracking on the newest scan, called from every control tick
        if not self.use_scan_match or getattr(self, 'wall_edt', None) is None \
                or self.laser_off is None or getattr(self, 'pose_meas', None) is None:
            return
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if ts - getattr(self, '_last_match_ts', -1.0) < 0.02:
            return
        self._last_match_ts = ts
        lx, ly, lyaw = self.laser_off
        rr = np.asarray(m.ranges, dtype=float)
        aa = m.angle_min + np.arange(len(rr)) * m.angle_increment
        okm = np.isfinite(rr) & (rr > 0.1) & (rr < 8.0)
        mt = getattr(self, 'matched', None)
        R, A = rr[okm], aa[okm]
        if mt is not None:
            guess = self.propagate(mt[1:], mt[0], ts)
            (mx, my, myaw), inl = self.scan_match(guess, R, A, lx, ly, lyaw)
            if inl <= 0.7:
                (mx, my, myaw), inl = self.relocalise(guess, R, A, lx, ly, lyaw)
                if math.hypot(mx - guess[0], my - guess[1]) > 0.35 or \
                        abs(math.atan2(math.sin(myaw - guess[2]), math.cos(myaw - guess[2]))) > 0.2 or inl < 0.8:
                    inl = 0.0       # a re-found pose far from the odometry prediction is not trusted
            if inl <= 0.7 and self.match_fail >= 100:
                # lost for ~2 s: last resort, the localisation estimate if it fits the map very well
                pf = self.pose_at(ts)
                if self.inlier_frac(pf, R, A, lx, ly, lyaw) > 0.85:
                    (mx, my, myaw), inl = self.scan_match(pf, R, A, lx, ly, lyaw)
        else:
            (mx, my, myaw), inl = self.relocalise(self.pose_at(ts), R, A, lx, ly, lyaw)
        if inl > 0.7:
            self.matched = (ts, mx, my, myaw); self.match_fail = 0
        else:
            self.match_fail += 1
        self.match_inl = inl

    def lap_cb(self, m):
        # obstacles are re-spawned every lap
        self.mem_pts = np.zeros((0, 2)); self.mem_t = np.zeros(0)

    # ---------- perception ----------
    def update_obstacles(self, now):
        scan = self.scan_with_pose() if self.sync_scan else self.scan
        if scan is None:
            return
        if self.laser_off is None:
            try:  # static mounting offset only; the car pose comes from the localization estimate
                st = self.tf_buffer.lookup_transform('car_state/base_link', scan.header.frame_id, rclpy.time.Time())
                self.laser_off = (st.transform.translation.x, st.transform.translation.y, yaw_of(st.transform.rotation))
                self.get_logger().info(f'laser offset {self.laser_off}')
            except Exception:
                return
        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > 0.05) & (r < 8.0)
        r, a = r[ok], a[ok]
        ts = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if ts == getattr(self, '_last_scan_ts', None):
            return
        self._last_scan_ts = ts
        tracking = (self.use_scan_match and getattr(self, 'matched', None) is not None and self.match_fail < 25)
        if self.use_scan_match and not tracking:
            # localisation not confirmed by the map: projecting hits with it would plant ghost obstacles
            self.stats['skipped_scans'] = self.stats.get('skipped_scans', 0) + 1
            return
        if not tracking and self.pose_gap(ts) > self.max_pose_gap:
            self.stats['skipped_scans'] = self.stats.get('skipped_scans', 0) + 1
            return            # only scans with a pose sample close in time feed the obstacle memory
        tf = None
        if self.use_tf_scan:
            try:
                tf = self.tf_buffer.lookup_transform('map', scan.header.frame_id, scan.header.stamp,
                                                     timeout=rclpy.duration.Duration(seconds=0.03))
            except Exception:
                try:
                    tf = self.tf_buffer.lookup_transform('map', scan.header.frame_id, rclpy.time.Time())
                except Exception:
                    tf = None
        if tf is not None:
            ox, oy = tf.transform.translation.x, tf.transform.translation.y
            yaw = yaw_of(tf.transform.rotation)
        else:
            px, py, pyaw = self.pose_at(ts)
            lx, ly, lyaw = self.laser_off
            if self.use_scan_match and getattr(self, 'wall_edt', None) is not None:
                rr = np.asarray(scan.ranges, dtype=float)
                aa = scan.angle_min + np.arange(len(rr)) * scan.angle_increment
                okm = np.isfinite(rr) & (rr > 0.1) & (rr < 8.0)
                mt = getattr(self, 'matched', None)
                if mt is not None and self.match_fail < 25:
                    px, py, pyaw = self.propagate(mt[1:], mt[0], ts)   # matched in scan_cb (same or newer scan)
            ox = px + math.cos(pyaw) * lx - math.sin(pyaw) * ly
            oy = py + math.sin(pyaw) * lx + math.cos(pyaw) * ly
            yaw = pyaw + lyaw
        self.tf_used = tf is not None
        ga = a + yaw
        hits = np.stack([ox + r * np.cos(ga), oy + r * np.sin(ga)], axis=1)
        s, d, i = self.frenet(hits)
        wdh = self.wall_dist(hits)
        h = getattr(self, 'pose_hist', None)
        self.align = (float(np.mean(wdh < 0.12)), (ts - h[-1][0]) if h else 0.0, float(np.median(wdh)))
        # obstacle candidates: inside the placement corridor and away from mapped walls
        inside = (d < self.DLwp[i] - self.gate_margin) & (d > -self.DRwp[i] + self.gate_margin) & (wdh > 0.10)
        hits = hits[inside]
        self.sensor = np.array([ox, oy])
        if len(hits):
            self.mem_pts = np.concatenate([self.mem_pts, hits])
            self.mem_t = np.concatenate([self.mem_t, np.full(len(hits), now)])
        fresh = self.mem_t > now - self.memory_s
        self.mem_pts, self.mem_t = self.mem_pts[fresh], self.mem_t[fresh]
        if len(self.mem_pts):  # 4 cm voxel memory, newest stamp wins
            key = np.round(self.mem_pts / 0.03).astype(np.int64)
            key = key[:, 0] * 1000003 + key[:, 1]
            order = np.argsort(-self.mem_t, kind='stable')
            _, u = np.unique(key[order], return_index=True)
            u = order[u]
            self.mem_pts, self.mem_t = self.mem_pts[u], self.mem_t[u]

    def obstacle_outlines(self):
        """Cluster remembered hits (0.12 m linkage) and fit one known-size box per cluster."""
        pts = self.mem_pts
        if len(pts) < 3:
            self.obs_pts = np.zeros((0, 2)); return
        from scipy.sparse.csgraph import connected_components
        tree = cKDTree(pts)
        graph = tree.sparse_distance_matrix(tree, 0.12, output_type='coo_matrix')
        ncomp, lab = connected_components(graph, directed=False)
        sensor = getattr(self, 'sensor', pts.mean(axis=0))
        out = []
        mt = self.mem_t
        tnew = mt.max() if len(mt) else 0.0
        for c in range(ncomp):
            sel = lab == c
            cp = pts[sel]
            if len(cp) < 3:
                continue
            o = self.box_outline(cp, sensor)
            if o is None:
                # too long for one box: refit on the newest hits. Away from the walls keep those hits
                # even if they still do not fit one box (an obstacle seen from shifting poses); next to a
                # wall accept only a box-sized fit, so a wall smeared by pose error is not planted as
                # an obstacle while a real box touching the wall-side hits is still kept.
                self.stats['long_clusters'] = self.stats.get('long_clusters', 0) + 1
                cn = cp[mt[sel] >= tnew - 0.15]
                if len(cn) >= 3:
                    o = self.box_outline(cn, sensor)
                    if o is None:
                        far = self.wall_dist(cn) > self.near_wall_split
                        if self.wall_dist(cp).min() > 0.3:
                            o = cn
                        elif far.sum() >= 3:
                            o = self.box_outline(cn[far], sensor)
            if o is not None and len(o):
                out.append(o)
        self.obs_pts = np.concatenate(out) if out else np.zeros((0, 2))

    def box_outline(self, pts, sensor):
        """Outline points of the known-size box that explains a visible cluster."""
        side = self.box_side
        ext = np.percentile(pts, 95, axis=0) - np.percentile(pts, 5, axis=0)   # robust to a few strays
        if np.hypot(*ext) > self.max_cluster:
            # every obstacle is one known-size box (diagonal 0.42 m) and boxes are >= 0.5 m apart:
            # a longer streak is a mapped wall smeared by pose error, not an obstacle
            return None
        corners = None
        if fit_visible_square is not None and len(pts) >= 6:
            try:
                fit = fit_visible_square(pts, sensor, side)
                if fit is not None:
                    corners = np.asarray(fit.corners, dtype=float)
            except Exception:
                corners = None
        if corners is None:
            # one visible face: PCA line, box extends away from the sensor;
            # an incompletely seen face is extended to both sides (unknown which)
            c = pts.mean(axis=0)
            u = np.linalg.svd(pts - c)[2][0]
            proj = (pts - c) @ u
            lo, hi = proj.min(), proj.max()
            short = min(0.06, max(0.0, side - (hi - lo)) / 2)
            lo, hi = lo - short, hi + short
            nrm = np.array([-u[1], u[0]])
            if nrm @ (c - sensor) < 0:
                nrm = -nrm
            a, b = c + u * lo, c + u * hi
            corners = np.array([a, b, b + nrm * side, a + nrm * side])
        out = []
        for k in range(4):
            p0, p1 = corners[k], corners[(k + 1) % 4]
            m = max(2, int(np.hypot(*(p1 - p0)) / 0.03) + 1)
            out.append(p0 + (p1 - p0) * np.linspace(0, 1, m)[:, None])
        return np.concatenate(out)

    def footprint_free(self, x, y, th, otree, margin=0.03):
        cx = x + CIRCLE_OFFS * math.cos(th); cy = y + CIRCLE_OFFS * math.sin(th)
        pts = np.stack([cx, cy], axis=1)
        if np.any(self.wall_dist(pts) - CIRCLE_R < margin):
            return False
        if otree is not None:
            d, _ = otree.query(pts)
            if np.any(d - CIRCLE_R < margin):
                return False
        return True

    def obs_outside_body(self, x, y, yaw):
        """Obstacle points minus those inside the current body circles: the simulator has not reported a
        collision, so such points are noise or memory smear and would otherwise block every way out."""
        obs = getattr(self, 'obs_pts', np.zeros((0, 2)))
        if len(obs):
            cc = np.stack([x + CIRCLE_OFFS * math.cos(yaw), y + CIRCLE_OFFS * math.sin(yaw)], 1)
            dmin = np.min(np.hypot(obs[:, None, 0] - cc[None, :, 0], obs[:, None, 1] - cc[None, :, 1]), axis=1)
            obs = obs[dmin > CIRCLE_R]
        return obs

    def hybrid_astar(self, x, y, yaw):
        """Forward-only Hybrid A* used only to recover when the lattice is stuck (see hafast.py)."""
        obs = self.obs_outside_body(x, y, yaw)
        # prefer a path with room for pure-pursuit corner cutting; accept the tight margin only if needed
        for margin, budget in ((self.ha_margin_safe, 0.5 * self.ha_budget), (self.ha_margin, self.ha_budget)):
            path, info = _hafast(x, y, yaw, self.wall_dist, obs, lambda xy: self.frenet(xy)[0],
                                 lambda s: float(self.PSI[self.idx_of_s(s)]), self.L, CIRCLE_OFFS, CIRCLE_R,
                                 goal_prog=self.ha_goal, margin=margin, budget=budget)
            info['margin'] = margin
            if path is not None:
                break
        self._ha_info = info
        return path

    def ha_path_blocked(self, ha, x, y, yaw):
        """True if the remaining recovery path now touches a newly seen obstacle point (same point set the
        search used, so a path is not dropped the moment it is found)."""
        obs = self.obs_outside_body(x, y, yaw)
        if not len(obs):
            return False
        j0 = int(np.argmin(np.hypot(ha[:, 0] - x, ha[:, 1] - y)))
        rest = ha[j0:]
        cx = rest[:, 0:1] + CIRCLE_OFFS[None, :] * np.cos(rest[:, 2:3])
        cy = rest[:, 1:2] + CIRCLE_OFFS[None, :] * np.sin(rest[:, 2:3])
        d, _ = cKDTree(obs).query(np.stack([cx.ravel(), cy.ravel()], 1))
        return bool(np.any(d - CIRCLE_R < 0.0))

    # ---------- planning ----------
    def plan(self, x, y, yaw, v):
        s0, d0, i0 = self.frenet(np.array([[x, y]]))
        s0, d0, i0 = float(s0[0]), float(d0[0]), int(i0[0])
        dpsi = math.atan2(math.sin(yaw - self.PSI[i0]), math.cos(yaw - self.PSI[i0]))
        dd0 = math.tan(max(-1.2, min(1.2, dpsi)))
        H = max(4.0, 1.1 * v + 2.5)
        # margins grow with speed (tracking error and the simulator's v*5 ms look-ahead grow with speed)
        wall_margin = self.wall_margin + self.margin_gain_wall * v
        obs_margin = self.obs_margin + self.margin_gain_obs * v
        kappa_max = self.kappa_max
        if self.escape:
            # stuck at (nearly) zero speed: the simulator's collision test reduces to contact,
            # so only require no contact, allow full steering lock and creep out slowly
            wall_margin, obs_margin, kappa_max = self.esc_margin, self.esc_margin, 1.35
        ss = np.arange(0.0, H + 1e-9, 0.2)
        n = len(ss)
        idx = self.idx_of_s(s0 + ss)
        lo = -self.DR[idx] + HALF_W + wall_margin
        hi = self.DL[idx] - HALF_W - wall_margin
        lo_min, hi_max = lo.min(), hi.max()
        targets = np.arange(-2.5, 2.5001, 0.1)
        targets = targets[(targets > lo_min - 0.1) & (targets < hi_max + 0.1)]
        if len(targets) == 0:
            targets = np.array([0.0])
        scale = max(1.0, v / 4.0)
        Lts = np.array([1.2, 1.6, 2.2]) * scale
        Lr = 1.6 * scale                      # length of the return to the raceline
        holds = [0.6, 1.8, None]              # hold the offset, then return (None: keep it)
        cand_d, cand_t, cand_L = [], [], []
        for Lt in Lts:
            u = np.clip(ss / Lt, 0, 1)
            # quintic with d(0)=d0, d'(0)=dd0, d''(0)=0, d(Lt)=target, d'(Lt)=d''(Lt)=0
            h00 = 1 - 10 * u**3 + 15 * u**4 - 6 * u**5
            h10 = (u - 6 * u**3 + 8 * u**4 - 3 * u**5) * Lt
            h01 = 10 * u**3 - 15 * u**4 + 6 * u**5
            D1 = d0 * h00[None, :] + dd0 * h10[None, :] + targets[:, None] * h01[None, :]
            for hold in holds:
                if hold is None:
                    cand_d.append(D1); cand_t.append(targets); cand_L.append(np.full(len(targets), Lt))
                    continue
                ur = np.clip((ss - Lt - hold) / Lr, 0, 1)
                back = 10 * ur**3 - 15 * ur**4 + 6 * ur**5   # 0 -> 1 smooth step
                # second stage: back to the raceline, or on to a second offset (S-shaped manoeuvres,
                # e.g. swing wide first, then cut into a gap on the other side)
                for d2 in self.second_targets:
                    D = D1 * (1 - back)[None, :] + d2 * back[None, :]
                    cand_d.append(D); cand_t.append(targets); cand_L.append(np.full(len(targets), Lt))
        D = np.concatenate(cand_d); TG = np.concatenate(cand_t); LT = np.concatenate(cand_L)
        # track bounds (start is allowed to be outside: only require not getting worse)
        # footprint vs mapped walls (distance transform), with the same non-worsening start rule
        xy_all = self.cart(np.tile(s0 + ss, len(D)), D.ravel()).reshape(len(D), n, 2)
        hd_all = np.arctan2(np.gradient(xy_all[:, :, 1], axis=1), np.gradient(xy_all[:, :, 0], axis=1))
        cen_all = np.stack([xy_all[:, :, None, 0] + CIRCLE_OFFS[None, None, :] * np.cos(hd_all)[:, :, None],
                            xy_all[:, :, None, 1] + CIRCLE_OFFS[None, None, :] * np.sin(hd_all)[:, :, None]], axis=-1)
        WD = self.wall_dist(cen_all.reshape(-1, 2)).reshape(len(D), n, len(CIRCLE_OFFS)).min(axis=2) - CIRCLE_R
        # kinematic feasibility: max steering 0.419 rad on a 0.33 m wheelbase -> |kappa| <= 1.35 1/m
        kap_all = np.abs(np.gradient(np.unwrap(hd_all, axis=1), axis=1)) / max(ss[1] - ss[0], 1e-3)
        # friction: a path driven at the current speed must stay below a_plan lateral acceleration
        kappa_lim = min(kappa_max, self.a_plan / max(v, 0.5) ** 2)
        kin_ok = kap_all[:, 1:].max(axis=1) <= kappa_lim
        wfloor = np.minimum(wall_margin, WD[:, :1] - 0.005)
        bound_ok = np.all((WD >= wall_margin) | ((ss[None, :] < 1.2) & (WD >= wfloor)), axis=1) & kin_ok
        # footprint vs obstacle points
        clear = np.full(len(D), 9.0)
        win = np.zeros(0, dtype=bool)
        obs = getattr(self, 'obs_pts', np.zeros((0, 2)))
        if len(obs):
            ms, md, _ = self.frenet(obs)
            rel = (ms - s0 + self.L / 2) % self.L - self.L / 2
            win = (rel > -1.0) & (rel < H + 1.0)
        C = np.full((len(D), n), 9.0)
        cand = np.flatnonzero(bound_ok) if bound_ok.any() else np.arange(len(D))
        if win.any() and len(cand):
            otree = cKDTree(obs[win])
            dist, _ = otree.query(cen_all[cand].reshape(-1, 2), distance_upper_bound=1.0)
            C[cand] = np.minimum(dist, 1.0).reshape(len(cand), n, len(CIRCLE_OFFS)).min(axis=2) - CIRCLE_R
        # near the start a path may stay as close as the car already is,
        # but never closer; beyond 0.8 m the full margin is required
        near = ss[None, :] < 0.8
        floor = np.maximum(0.0, np.minimum(obs_margin, C[:, :1] - 0.005))   # never overlap a box
        obs_ok = np.all((C >= obs_margin) | (near & (C >= floor)), axis=1)
        clear = np.where(ss[None, :] >= 0.8, C, 9.0).min(axis=1)
        # clearance (obstacles and walls) over the next 2 m, used to slow down in tight gaps
        self.tight = np.minimum(np.where(ss[None, :] < 2.0, C, 9.0).min(axis=1),
                                np.where(ss[None, :] < 2.0, WD, 9.0).min(axis=1))
        ok = bound_ok & obs_ok
        curv = np.abs(np.gradient(np.gradient(D, axis=1), axis=1)).max(axis=1) / 0.04
        cost = (self.w_dev * np.abs(D).mean(axis=1) + self.w_cons * np.abs(TG - self.prev_target)
                + self.w_clear / (np.minimum(clear, 1.0) + 0.05)
                + self.w_clear / (np.minimum(WD.min(axis=1), 1.0) + 0.05) + 0.05 * curv + 0.3 / LT)
        self.diag = dict(s0=round(s0, 2), d0=round(d0, 2), n=len(D), bound_ok=int(bound_ok.sum()),
                         best_clear=round(float(np.max(np.where(bound_ok, clear, -9))), 3), mem=len(self.mem_pts))
        self.plan_vcap = 99.0
        if not ok.any() and v > 1.0 and not self.escape:
            # The margins grow with speed. Rather than a full stop from speed (hard braking makes the
            # simulated car oversteer and spin), look for a path that is clean at a lower speed and slow
            # down to that speed while following it; the next tick re-checks at the new speed.
            in_cand = np.zeros(len(D), dtype=bool); in_cand[cand] = True   # C is only valid for these
            for vt in (0.7 * v, 0.5 * v, 0.3 * v):
                wm = self.wall_margin + self.margin_gain_wall * vt
                om = self.obs_margin + self.margin_gain_obs * vt
                kin_t = kap_all[:, 1:].max(axis=1) <= min(kappa_max, self.a_plan / max(vt, 0.5) ** 2)
                wf = np.minimum(wm, WD[:, :1] - 0.005)
                b_t = np.all((WD >= wm) | ((ss[None, :] < 1.2) & (WD >= wf)), axis=1) & kin_t
                fl = np.maximum(0.0, np.minimum(om, C[:, :1] - 0.005))
                o_t = np.all((C >= om) | (near & (C >= fl)), axis=1)
                ok_t = b_t & o_t & in_cand
                if ok_t.any():
                    ok = ok_t; self.plan_vcap = vt
                    self.stats['slowed_plan'] = self.stats.get('slowed_plan', 0) + 1
                    break
        if ok.any():
            k = int(np.argmin(np.where(ok, cost, np.inf)))
            found = True
            self.last_good = (time.monotonic(), self.cart(s0 + ss, D[k]))
        else:
            # no clean path: largest true clearance to walls and obstacles over the whole path
            both = np.minimum(C.min(axis=1), WD.min(axis=1))
            both = np.where(kin_ok, both, -9.0)
            k = int(np.argmax(both))
            found = False
            self.fallback_clear = float(both[k])
        self.prev_target = float(TG[k])
        self.tight_k = float(self.tight[k])
        path = self.cart(s0 + ss, D[k])
        lg = getattr(self, 'last_good', None)
        if not found and lg is not None and time.monotonic() - lg[0] < 0.6:
            path = lg[1]          # brake along the last collision-free plan instead of swerving
        return path, ss, idx, D[k], float(clear[k]), found

    def tick(self):
        try:
            self._tick()
        except Exception as e:  # keep the node alive; command a stop for this cycle
            self.get_logger().error(f'tick failed: {e!r}')
            msg = AckermannDriveStamped(); msg.drive.speed = 0.0; msg.drive.steering_angle = 0.0
            self.drive_pub.publish(msg)

    def started(self, now):
        if self.start_delay < 0.0:
            return True
        if self._rm_seen is None:
            if self.count_publishers('/sim/lap_count') == 0:
                return False
            self._rm_seen = now
            self.get_logger().info(f'race manager is up: starting in {self.start_delay:.0f} s')
        return now - self._rm_seen >= self.start_delay

    def _tick(self):
        if self.pose is None:
            return
        t0 = time.perf_counter(); now = time.monotonic()
        if not self.started(now):
            stop = AckermannDriveStamped(); stop.drive.speed = 0.0
            self.drive_pub.publish(stop)
            return
        tp = time.perf_counter()
        if self.scan is not None:
            self.track_scan(self.scan)
        t1 = time.perf_counter()
        self.update_obstacles(now)
        self.obstacle_outlines()
        t2 = time.perf_counter()
        self.prof = getattr(self, 'prof', np.zeros(4)) + np.array([t1 - tp, t2 - t1, 0.0, 1.0])
        x, y, yaw = self.predicted_pose()
        v = max(0.0, self.v)
        self._pose_used = (x, y, yaw)
        stuck_for = now - getattr(self, '_last_found', now)
        # escape (relaxed margins, creep) latches until the car has actually moved: otherwise the relaxed
        # plan found at standstill resets the stuck timer, the next tick plans with normal margins again,
        # finds nothing and stops -- 0.4 m/s for one tick, then 0, forever
        esc = getattr(self, '_esc', None)
        if esc is not None and (math.hypot(x - esc[0], y - esc[1]) > self.escape_move or now - esc[2] > self.escape_hold):
            esc = self._esc = None
        if esc is None and v < 0.3 and stuck_for > 0.5:
            esc = self._esc = (x, y, now)
        self.escape = esc is not None
        ha = getattr(self, 'ha_path', None)
        if ha is not None and (now - self.ha_time > 10.0 or np.hypot(ha[-1, 0] - x, ha[-1, 1] - y) < 0.3
                               or self.ha_path_blocked(ha, x, y, yaw)):
            ha = self.ha_path = None
        t3 = time.perf_counter()
        path, ss, idx, dk, clear, found = self.plan(x, y, yaw, v)
        self.prof[2] += time.perf_counter() - t3
        if found:
            self._last_found = now
            self.ha_path = None
        else:
            if self.escape and ha is None and now - getattr(self, '_ha_try', 0.0) > getattr(self, '_ha_wait', 0.5):
                self._ha_try = now
                stop = AckermannDriveStamped(); stop.drive.speed = 0.0   # hold still while searching
                self.drive_pub.publish(stop)
                t_ha = time.perf_counter()
                ha = self.hybrid_astar(x, y, yaw)
                self.get_logger().warn(f'hybrid A* recovery: {"found %d pts" % len(ha) if ha is not None else "none"} '
                                       f'in {(time.perf_counter() - t_ha) * 1000:.0f} ms {getattr(self, "_ha_info", "")}')
                # a failed search is retried after 2 s (each costs up to two time budgets at standstill)
                self._ha_wait = 0.5 if ha is not None else 2.0
                if ha is not None:
                    self.ha_path, self.ha_time = ha, now
            if ha is not None:
                j0 = int(np.argmin(np.hypot(ha[:, 0] - x, ha[:, 1] - y)))
                path, found = ha[j0:, :2] if len(ha) - j0 >= 3 else ha[-3:, :2], True
                self.recovering = True
        # speed: raceline profile, path curvature, braking toward the end of a blocked path
        idx = self.frenet(path)[2]          # raceline index of every point of the path actually followed
        dxy = np.diff(path, axis=0)
        hd = np.unwrap(np.arctan2(dxy[:, 1], dxy[:, 0]))
        kap = np.abs(np.gradient(hd) / 0.2)
        vlim = np.minimum(self.VX[idx[:-1]] * self.speed_scale, np.sqrt(self.a_lat / np.maximum(kap, 1e-3)))
        vlim = np.append(vlim, vlim[-1])
        # backward braking pass
        for j in range(len(vlim) - 2, -1, -1):
            vlim[j] = min(vlim[j], math.sqrt(vlim[j + 1] ** 2 + 2 * self.a_brake * 0.2))
        speed = float(vlim[min(len(vlim) - 1, 2)])
        # development diagnostics: which limit sets the speed (logged in the trace)
        j2 = min(len(vlim) - 1, 2)
        v_rl = float(self.VX[idx[min(j2, len(idx) - 1)]] * self.speed_scale)
        v_cv = float(math.sqrt(self.a_lat / max(kap[min(j2, len(kap) - 1)], 1e-3))) if len(kap) else 99.0
        lims = {'raceline': v_rl, 'curv': v_cv, 'brake': speed}
        # do not outrun what the lidar can see around corners: stop within the visible stretch
        sensor = getattr(self, 'sensor', np.array([x, y]))
        vis = self.visible_length(path, sensor)
        lims['vis'] = math.sqrt(max(0.0, 2 * self.a_vis * (vis - self.vis_reserve))) + 1.0
        speed = min(speed, lims['vis'])
        self.vis_len = vis
        lims['vcap'] = getattr(self, 'plan_vcap', 99.0)
        speed = min(speed, lims['vcap'])
        if self.escape and found:
            lims['escape'] = 0.4
            speed = min(speed, 0.4)
        # clearance of the current body to every obstacle point (none excluded)
        obs_all = getattr(self, 'obs_pts', np.zeros((0, 2)))
        if len(obs_all):
            cc = np.stack([x + CIRCLE_OFFS * math.cos(yaw), y + CIRCLE_OFFS * math.sin(yaw)], 1)
            body_clear = float(np.min(np.hypot(obs_all[:, None, 0] - cc[None, :, 0], obs_all[:, None, 1] - cc[None, :, 1]))) - CIRCLE_R
        else:
            body_clear = 9.0
        prev_clear = getattr(self, '_body_clear', 9.0)
        self._body_clear = body_clear
        if getattr(self, 'ha_path', None) is not None:
            lims['ha'] = self.ha_speed
            speed = min(speed, self.ha_speed)
            if body_clear < self.ha_guard_clear and prev_clear - body_clear > self.ha_guard_drop:
                # recovery paths run at full lock round boxes only partly seen at the corner; when the rest
                # of a box shows up right next to the body (clearance drops at once), the old path goes
                # through it: stop and search again from here instead of driving on
                speed = 0.0
                self.ha_path = None
                self._ha_try = 0.0
                self.stats['ha_guard'] = self.stats.get('ha_guard', 0) + 1
        # tight gap ahead (obstacle or wall within a few cm): drive through slowly and precisely
        lims['tight'] = self.v_tight0 + self.v_tight_gain * max(0.0, self.tight_k)
        speed = min(speed, lims['tight'])
        order = ['escape', 'ha', 'tight', 'vcap', 'vis', 'curv', 'raceline', 'brake']
        self.lim_name = min(order, key=lambda k: (lims.get(k, 99.0), order.index(k)))
        if self.tight_k < 0.0 and getattr(self, 'ha_path', None) is None:
            # the body model already overlaps something within 2 m. With a clean plan that only means the
            # car is (conservatively) touching what it is next to -- the plan never gets closer than it is
            # now -- so creep out; without a plan, do not drive into it
            speed = min(speed, 0.4) if found else 0.0
        if not found:
            # no collision-free plan: brake hard along the last plan; creep only once nearly stopped
            creep = v < 1.0 and getattr(self, 'fallback_clear', -1.0) >= 0.05
            speed = 0.6 if creep else 0.0
            self.stats['no_path'] += 1
            if now - getattr(self, '_last_diag', 0.0) > 1.0:
                self._last_diag = now
                self.get_logger().warn(f'no path {self.diag} v {v:.2f}')
        elif clear < 0.12:
            speed = min(speed, 2.5)
        use_mppi = (self.mppi and found and not self.escape and getattr(self, 'ha_path', None) is None
                    and self.tight_k >= 0.0 and v > self.mppi_vmin and clear >= 0.12)
        if use_mppi:
            vr = self.VX[idx] * self.speed_scale
            for j in range(len(vr) - 2, -1, -1):
                vr[j] = min(vr[j], math.sqrt(vr[j + 1] ** 2 + 2 * self.a_brake * 0.2))
            # shortcut: the scalar caps (visibility, slowed plan, tight gap) hold over the whole horizon
            vr = np.minimum(vr, min(lims['vis'], lims['vcap'], lims['tight']))
        # pure pursuit
        Ld = max(self.la_min, min(2.4, self.la_min + self.la_gain * v))
        # regulated pure pursuit idea: on a tight path shorten the lookahead so the
        # chord does not cut the corner (about half the local turning radius)
        kmax = float(np.max(kap[:max(2, int(2.0 / 0.2))])) if len(kap) else 0.0
        if kmax > 1e-3:
            Ld = max(0.35, min(Ld, 0.6 / kmax))
        if getattr(self, 'ha_path', None) is not None:
            # recovery paths are planned close to walls at full lock; pure pursuit cuts a corner by about
            # Ld^2 / (8 R), so track them with a short lookahead
            Ld = min(Ld, self.ha_lookahead)
        dist = np.hypot(path[:, 0] - x, path[:, 1] - y)
        j = int(np.argmax(dist >= Ld)) if (dist >= Ld).any() else len(path) - 1
        tx, ty = path[j]
        alpha = math.atan2(ty - y, tx - x) - yaw
        steer = math.atan2(2 * WHEELBASE * math.sin(alpha), max(dist[j], 1e-3))
        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        if use_mppi:
            steer, speed, used = self.mppi_control(x, y, yaw, v, path, vr, steer, speed)
            if used:
                self.lim_name = 'mppi'
        else:
            self._mppi_nom = None
        self._steer_cmd = steer
        if self.trace_file:   # optional per-tick log (estimated pose and commands only)
            if not hasattr(self, '_trace'):
                self._trace = open(self.trace_file, 'w', buffering=1)
                self._trace.write('t,x,y,yaw,v,cmd,steer,Ld,kmax,vis,tight,found,d_end,lim\n')
            self._trace.write(f"{now:.3f},{x:.3f},{y:.3f},{yaw:.3f},{v:.2f},{speed:.2f},{steer:.3f},{Ld:.2f},"
                              f"{kmax:.2f},{getattr(self, 'vis_len', -1):.2f},{getattr(self, 'tight_k', -1):.3f},{int(found)},{dk[-1]:.2f},{'nopath' if not found else getattr(self, 'lim_name', '')}\n")
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed = speed; msg.drive.steering_angle = steer
        self.drive_pub.publish(msg)
        self.stats['ticks'] += 1; self.stats['ms'] += (time.perf_counter() - t0) * 1000
        self.stats['max_ms'] = max(self.stats.get('max_ms', 0.0), (time.perf_counter() - t0) * 1000)

    def mppi_rollout(self, x, y, yaw, v, U):
        """Kinematic bicycle with the simulator's actuators: steering rate 3.2 rad/s, speed loop
        4.755*dv accelerating / 19.02*dv braking, clipped at 9.51 m/s^2. U: (K, T, 2) steer, speed."""
        K, T, dt = U.shape[0], U.shape[1], 0.05
        px = np.full(K, x); py = np.full(K, y); ps = np.full(K, yaw); vv = np.full(K, max(v, 0.0))
        d = np.full(K, getattr(self, '_steer_cmd', 0.0))
        X = np.empty((K, T)); Y = np.empty((K, T)); P = np.empty((K, T)); V = np.empty((K, T)); D = np.empty((K, T))
        for k in range(T):
            d = d + np.clip(U[:, k, 0] - d, -3.2 * dt, 3.2 * dt)
            dv = U[:, k, 1] - vv
            a = np.clip(np.where(dv > 0, 4.755 * dv, 19.02 * dv), -9.51, 9.51)
            vv = np.maximum(vv + a * dt, 0.0)
            ps = ps + vv * np.tan(d) / WHEELBASE * dt
            px = px + vv * np.cos(ps) * dt; py = py + vv * np.sin(ps) * dt
            X[:, k], Y[:, k], P[:, k], V[:, k], D[:, k] = px, py, ps, vv, d
        return X, Y, P, V, D

    def mppi_cost(self, U, X, Y, P, V, D, path, vr, otree, v):
        K, T = X.shape
        dx = X[:, :, None] - path[None, None, :, 0]; dy = Y[:, :, None] - path[None, None, :, 1]
        d2 = dx * dx + dy * dy
        jn = np.argmin(d2, axis=2); dmin2 = np.take_along_axis(d2, jn[:, :, None], axis=2)[:, :, 0]
        over = np.maximum(V - vr[jn], 0.0)
        # commanded steering: the slow steering servo must not be used to hide an over-the-limit command
        alat = V * V * np.abs(np.tan(np.maximum(np.abs(U[:, :, 0]), np.abs(D)))) / WHEELBASE
        cx = X[:, :, None] + CIRCLE_OFFS[None, None, :] * np.cos(P)[:, :, None]
        cy = Y[:, :, None] + CIRCLE_OFFS[None, None, :] * np.sin(P)[:, :, None]
        pts = np.stack([cx.ravel(), cy.ravel()], 1)
        clr = self.wall_dist(pts) - CIRCLE_R - (self.wall_margin + self.margin_gain_wall * v)
        if otree is not None:
            od, _ = otree.query(pts, distance_upper_bound=1.0)
            clr = np.minimum(clr, np.minimum(od, 1.0) - CIRCLE_R - (self.obs_margin + self.margin_gain_obs * v))
        clr = clr.reshape(K, T, len(CIRCLE_OFFS)).min(axis=2)
        dmin = np.sqrt(dmin2)
        cost = (30.0 * dmin2.sum(1) + 200.0 * (np.maximum(dmin - 0.25, 0.0) ** 2).sum(1) + 20.0 * (over ** 2).sum(1)
                + 2.0 * (np.maximum(alat - self.mppi_alat, 0.0) ** 2).sum(1)
                + 1000.0 * (clr < 0.0).sum(1)
                + 0.5 * (np.diff(U[:, :, 0], axis=1) ** 2).sum(1)
                + 2.0 * (U[:, 0, 0] - getattr(self, '_steer_cmd', 0.0)) ** 2
                - 5.0 * jn[:, -1] * 0.2)                       # progress along the path (contouring)
        return cost, clr.min(axis=1)

    def mppi_control(self, x, y, yaw, v, path, vr, steer_pp, speed_pp):
        """Returns (steer, speed, used). Pure pursuit is sample 1; any colliding answer falls back."""
        K, T = self.mppi_k, self.mppi_t
        # only the stretch of path the rollouts can reach (0.05 s steps at up to the cap speed, +1 m)
        nreach = int(math.ceil((max(v, float(vr.max())) * 0.05 * T + 1.0) / 0.2)) + 1
        path, vr = path[:nreach], vr[:nreach]
        nom = getattr(self, '_mppi_nom', None)
        if nom is None or nom.shape[0] != T:
            nom = np.tile([steer_pp, speed_pp], (T, 1))
        else:
            nom = np.vstack([nom[1:], nom[-1:]])
        U = nom[None, :, :] + self._rng.normal(0.0, 1.0, (K, T, 2)) * np.array([0.08, 1.0])
        U[0] = nom
        U[1, :, 0] = steer_pp; U[1, :, 1] = speed_pp
        # fixed seeds: random samples rarely reach "slow down and turn" from the warm start
        seeds = [(g * steer_pp, f * float(vr[0])) for g in (0.6, 1.0, 1.3) for f in (0.5, 0.7, 0.85, 1.0)]
        for q, (sg, sv) in enumerate(seeds):
            U[2 + q, :, 0] = sg; U[2 + q, :, 1] = sv
        U[:, :, 0] = np.clip(U[:, :, 0], -MAX_STEER, MAX_STEER)
        U[:, :, 1] = np.clip(U[:, :, 1], 0.0, float(vr.max()) + 0.5)
        obs = getattr(self, 'obs_pts', np.zeros((0, 2)))
        otree = cKDTree(obs) if len(obs) else None
        X, Y, P, V, D = self.mppi_rollout(x, y, yaw, v, U)
        cost, cmin = self.mppi_cost(U, X, Y, P, V, D, path, vr, otree, v)
        wts = np.exp(-(cost - cost.min()) / 0.5); wts /= wts.sum()
        new = (wts[:, None, None] * U).sum(axis=0)
        # check the averaged sequence itself; an average of safe samples can still clip a box
        Xn, Yn, Pn, Vn, Dn = self.mppi_rollout(x, y, yaw, v, new[None])
        _, cn = self.mppi_cost(new[None], Xn, Yn, Pn, Vn, Dn, path, vr, otree, v)
        if cn[0] < 0.0:
            b = int(np.argmin(cost))
            if cmin[b] < 0.0:
                self._mppi_nom = None
                self.stats['mppi_fallback'] = self.stats.get('mppi_fallback', 0) + 1
                return steer_pp, speed_pp, False
            new = U[b].copy()
        self._mppi_nom = new
        steer = float(np.clip(new[0, 0], -MAX_STEER, MAX_STEER))
        speed = float(min(new[0, 1], vr[0]))
        return steer, speed, True

    def report(self):
        f = lambda q: 'None' if q is None else '(%.2f,%.2f,%.2f)' % tuple(q[-3:])
        now = self.get_clock().now().nanoseconds * 1e-9
        self.get_logger().info(
            f"POSE pf={f(getattr(self, 'pose_meas', None))} pf_t={getattr(self, 'pose_meas_t', 0) - now:+.3f} "
            f"used={f(getattr(self, '_pose_used', None))} scan_t={getattr(self, '_last_scan_ts', now) - now:+.3f}")
        t = max(1, self.stats['ticks'])
        al = getattr(self, 'align', None)
        if al:
            self.get_logger().info(f'align wall_frac {al[0]:.2f} scan-pose dt {al[1]*1000:.1f} ms median_wd {al[2]:.3f} tf {getattr(self, "tf_used", None)}')
        self.get_logger().info(f"slowed_plan {self.stats.get('slowed_plan', 0)} skipped_scans {self.stats.get('skipped_scans', 0)} long_clusters {self.stats.get('long_clusters', 0)} max_ms {self.stats.get('max_ms', 0):.0f} match_fail {self.match_fail} prof_ms {np.round(1000 * getattr(self, 'prof', np.ones(4))[:3] / max(1.0, getattr(self, 'prof', np.ones(4))[3]), 1)} ticks {self.stats['ticks']} no_path {self.stats['no_path']} "
                               f"mean_ms {self.stats['ms'] / t:.1f} mem {len(self.mem_pts)} v {self.v:.2f}")


def main():
    rclpy.init()
    n = LatticePP()
    try:
        rclpy.spin(n)   # single thread (a multithreaded executor slows the numpy work through the GIL)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
