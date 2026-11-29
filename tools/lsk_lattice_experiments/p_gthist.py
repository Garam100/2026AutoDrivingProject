p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''            self.create_subscription(Odometry, '/car_state/odom_GT',
                                     lambda m: setattr(self, '_gt_dbg', (m.pose.pose.position.x, m.pose.pose.position.y,
                                                                         yaw_of(m.pose.pose.orientation))), qos)'''
new = '''            self._gt_hist = deque(maxlen=600)
            def _gt_cb(m):
                g = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
                self._gt_dbg = g
                self._gt_hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,) + g)
            self.create_subscription(Odometry, '/car_state/odom_GT', _gt_cb, 50)'''
assert old in t; t = t.replace(old, new)
old = '''        self.match_inl = inl'''
new = '''        self.match_inl = inl
        gh = getattr(self, '_gt_hist', None)
        if gh and inl > 0.7:   # development diagnostics: matched pose vs GT at the same stamp
            times = np.array([g[0] for g in gh]); j = int(np.argmin(np.abs(times - ts)))
            if abs(times[j] - ts) < 0.015:
                e = math.hypot(mx - gh[j][1], my - gh[j][2])
                self._match_err = getattr(self, '_match_err', []) + [(e, abs(times[j] - ts), self.v)]'''
assert old in t; t = t.replace(old, new, 1)
old = '''    def report(self):'''
new = '''    def report(self):
        me = getattr(self, '_match_err', None)
        if me:
            a = np.array(me[-200:])
            self.get_logger().info(f'MATCHERR median {np.median(a[:, 0]):.3f} p90 {np.percentile(a[:, 0], 90):.3f} '
                                   f'(n {len(a)}, mean v {a[:, 2].mean():.2f})')'''
assert old in t; t = t.replace(old, new, 1)
open(p, 'w').write(t)
print('patched')
