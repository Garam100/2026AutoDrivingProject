"""p_final.py SRC DST : submission copy of the driving node -- no ground-truth code paths, no debug dumps.
Every replacement must match exactly once (the script stops otherwise)."""
import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()


def rep(old, new):
    global t
    assert t.count(old) == 1, old[:80]
    t = t.replace(old, new)


# --- ground truth: subscriptions, parameters and every branch that used them
rep("""        self.pose_source = p('pose_source', 'pf').value  # 'pf' (estimated) or 'gt' (development only)
""", "")
rep("""        if self.pose_source == 'gt':
            self.create_subscription(Odometry, '/car_state/odom_GT', self.odom_cb, qos, callback_group=sens)
        else:
            self.create_subscription(PoseStamped, '/pf/viz/inferred_pose', self.pf_cb, qos, callback_group=sens)
            self.create_subscription(Odometry, '/early_fusion/odom', self.speed_cb, qos, callback_group=sens)
""", """        # pose: particle filter estimate; speed: EKF odometry (wheel odometry + IMU). No ground truth is used.
        self.create_subscription(PoseStamped, '/pf/viz/inferred_pose', self.pf_cb, qos, callback_group=sens)
        self.create_subscription(Odometry, '/early_fusion/odom', self.speed_cb, qos, callback_group=sens)
""")
rep("""        self.log_gt = bool(p('log_gt_for_eval', False).value)   # development diagnostics only
        if self.log_gt and self.pose_source != 'gt':
            self._gt_hist = deque(maxlen=600)
            def _gt_cb(m):
                g = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
                self._gt_dbg = g
                self._gt_hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,) + g)
            self.create_subscription(Odometry, '/car_state/odom_GT', _gt_cb, 50)
""", "")
rep("""    def odom_cb(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(q))
        self._push_pose(m.header.stamp, *self.pose)
        self.v = m.twist.twist.linear.x

""", "")
rep("""        if not q or not h or self.pose_source == 'gt':
            return self.scan""", """        if not q or not h:
            return self.scan""")
rep("""        if self.pose_source == 'gt' or not self.use_scan_match or getattr(self, 'wall_edt', None) is None \\""",
    """        if not self.use_scan_match or getattr(self, 'wall_edt', None) is None \\""")
rep("""        gh = getattr(self, '_gt_hist', None)
        if gh and inl > 0.7:   # development diagnostics: matched pose vs GT at the same stamp
            times = np.array([g[0] for g in gh]); j = int(np.argmin(np.abs(times - ts)))
            if abs(times[j] - ts) < 0.015:
                e = math.hypot(mx - gh[j][1], my - gh[j][2])
                self._match_err = getattr(self, '_match_err', []) + [(e, abs(times[j] - ts), self.v)]
""", "")
rep("""        if self.use_scan_match and self.pose_source != 'gt' and not tracking:""",
    """        if self.use_scan_match and not tracking:""")
rep("""        x, y, yaw = self.predicted_pose() if self.pose_source != 'gt' else self.pose""",
    """        x, y, yaw = self.predicted_pose()""")
rep("""    def _pose_err(self):
        g = getattr(self, '_gt_dbg', None)
        if g is None or self.pose is None:
            return 'nan,nan'
        pp = getattr(self, '_pose_used', self.pose)
        e = math.hypot(pp[0] - g[0], pp[1] - g[1])
        ey = math.atan2(math.sin(pp[2] - g[2]), math.cos(pp[2] - g[2]))
        return f'{e:.3f},{ey:.3f}'

""", "")
rep("""        me = getattr(self, '_match_err', None)
        if me:
            a = np.array(me[-200:])
            self.get_logger().info(f'MATCHERR median {np.median(a[:, 0]):.3f} p90 {np.percentile(a[:, 0], 90):.3f} '
                                   f'(n {len(a)}, mean v {a[:, 2].mean():.2f})')
        if self.pose_source != 'gt':
            f = lambda q: 'None' if q is None else '(%.2f,%.2f,%.2f)' % tuple(q[-3:])
            now = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info(
                f"POSE pf={f(getattr(self, 'pose_meas', None))} pf_t={getattr(self, 'pose_meas_t', 0) - now:+.3f} "
                f"match={f(getattr(self, 'matched', None))} match_t={(getattr(self, 'matched', (now,))[0]) - now:+.3f} "
                f"used={f(getattr(self, '_pose_used', None))} gt={f(getattr(self, '_gt_dbg', None))} "
                f"inl={getattr(self, 'match_inl', -1):.2f} scan_t={getattr(self, '_last_scan_ts', now) - now:+.3f}")
""", """        f = lambda q: 'None' if q is None else '(%.2f,%.2f,%.2f)' % tuple(q[-3:])
        now = self.get_clock().now().nanoseconds * 1e-9
        self.get_logger().info(
            f"POSE pf={f(getattr(self, 'pose_meas', None))} pf_t={getattr(self, 'pose_meas_t', 0) - now:+.3f} "
            f"used={f(getattr(self, '_pose_used', None))} scan_t={getattr(self, '_last_scan_ts', now) - now:+.3f}")
""")

# --- debug dumps to /tmp (offline crash analysis during development)
rep("""                self.get_logger().warn(f'no path {self.diag} v {v:.2f}')
                try:  # debug snapshot for offline analysis
                    np.savez('/tmp/lattice_nopath_%06d.npz' % self.stats['ticks'], obs=getattr(self, 'obs_pts', np.zeros((0, 2))),
                             mem=self.mem_pts, pose=np.array(self._pose_used), path=path)
                except Exception:
                    pass
""", """                self.get_logger().warn(f'no path {self.diag} v {v:.2f}')
""")
rep("""        if not hasattr(self, '_trace'):
            self._trace = open('/tmp/lattice_trace.csv', 'w', buffering=1)
            self._trace.write('t,x,y,yaw,v,cmd,steer,Ld,kmax,vis,tight,found,d_end,pos_err,yaw_err,lim\\n')
        self._trace.write(f"{now:.3f},{x:.3f},{y:.3f},{yaw:.3f},{v:.2f},{speed:.2f},{steer:.3f},{Ld:.2f},"
                          f"{kmax:.2f},{getattr(self, 'vis_len', -1):.2f},{getattr(self, 'tight_k', -1):.3f},{int(found)},{dk[-1]:.2f},{self._pose_err()},{'nopath' if not found else getattr(self, 'lim_name', '')}\\n")
        if self.stats['ticks'] % 4 == 0:   # rolling debug snapshots (last ~2 s) for crash analysis
            try:
                np.savez('/tmp/lattice_ring_%02d.npz' % ((self.stats['ticks'] // 4) % 20), t=now, obs=getattr(self, 'obs_pts', np.zeros((0, 2))),
                         mem=self.mem_pts, pose=np.array([x, y, yaw]), path=path, speed=speed, steer=steer,
                         sensor=getattr(self, 'sensor', np.zeros(2)), ha=0 if getattr(self, 'ha_path', None) is None else 1)
            except Exception:
                pass
""", """        if self.trace_file:   # optional per-tick log (estimated pose and commands only)
            if not hasattr(self, '_trace'):
                self._trace = open(self.trace_file, 'w', buffering=1)
                self._trace.write('t,x,y,yaw,v,cmd,steer,Ld,kmax,vis,tight,found,d_end,lim\\n')
            self._trace.write(f"{now:.3f},{x:.3f},{y:.3f},{yaw:.3f},{v:.2f},{speed:.2f},{steer:.3f},{Ld:.2f},"
                              f"{kmax:.2f},{getattr(self, 'vis_len', -1):.2f},{getattr(self, 'tight_k', -1):.3f},{int(found)},{dk[-1]:.2f},{'nopath' if not found else getattr(self, 'lim_name', '')}\\n")
""")
rep("""        if len(self.mem_pts):
            s, d, i = self.frenet(self.mem_pts)
            np.save('/tmp/lattice_mem_%d.npy' % int(time.time()), np.stack([s, d, self.DL[i], self.DR[i], self.wall_dist(self.mem_pts), self.mem_pts[:, 0], self.mem_pts[:, 1]], axis=1))
""", "")

# --- defaults = the benchmarked configuration (benchmarks ran with use_scan_match:=false)
rep("""        self.use_scan_match = bool(p('use_scan_match', True).value)""",
    """        self.use_scan_match = bool(p('use_scan_match', False).value)""")
rep("""        self.w_clear = float(p('w_clear', 0.6).value)
""", """        self.w_clear = float(p('w_clear', 0.6).value)
        self.trace_file = str(p('trace_file', '').value)   # '' = off
""")
# unused import
rep("from rclpy.executors import MultiThreadedExecutor\n", "")

for bad in ('odom_GT', 'pose_GT', '_gt_', 'pose_source', '/tmp/'):
    assert bad not in t, bad
open(dst, 'w').write(t)
print('written', dst)
