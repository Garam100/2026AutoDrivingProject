p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''    def pf_cb(self, m):
        q = m.pose.orientation
        self.pose = (m.pose.position.x, m.pose.position.y, yaw_of(q))
        self._push_pose(m.header.stamp, *self.pose)'''
new = '''    def pf_cb(self, m):
        q = m.pose.orientation
        self.pose_meas = (m.pose.position.x, m.pose.position.y, yaw_of(q))
        self.pose_meas_t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.pose = self.pose_meas
        self._push_pose(m.header.stamp, *self.pose_meas)'''
assert old in t; t = t.replace(old, new)
old = '''    def speed_cb(self, m):
        self.v = m.twist.twist.linear.x'''
new = '''    def speed_cb(self, m):
        self.v = m.twist.twist.linear.x
        self.wz = m.twist.twist.angular.z

    def predicted_pose(self):
        """Localisation output is ~0.1 s old: integrate odometry (speed, yaw rate) up to now."""
        pm = getattr(self, 'pose_meas', None)
        if pm is None:
            return self.pose
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = min(max(now - self.pose_meas_t, 0.0), 0.3)
        x, y, yaw = pm
        v, wz = self.v, getattr(self, 'wz', 0.0)
        n = 5
        for _ in range(n):
            yaw_mid = yaw + 0.5 * wz * dt / n
            x += v * math.cos(yaw_mid) * dt / n; y += v * math.sin(yaw_mid) * dt / n
            yaw += wz * dt / n
        self.pred_dt = dt
        return (x, y, yaw)'''
assert old in t; t = t.replace(old, new)
old = '''        x, y, yaw = self.pose; v = max(0.0, self.v)'''
new = '''        x, y, yaw = self.predicted_pose() if self.pose_source != 'gt' else self.pose
        v = max(0.0, self.v)'''
assert old in t; t = t.replace(old, new)
# log prediction horizon and compare predicted pose with GT in diagnostics
old = '''        e = math.hypot(self.pose[0] - g[0], self.pose[1] - g[1])
        ey = math.atan2(math.sin(self.pose[2] - g[2]), math.cos(self.pose[2] - g[2]))'''
new = '''        pp = getattr(self, '_pose_used', self.pose)
        e = math.hypot(pp[0] - g[0], pp[1] - g[1])
        ey = math.atan2(math.sin(pp[2] - g[2]), math.cos(pp[2] - g[2]))'''
assert old in t; t = t.replace(old, new)
old = '''        v = max(0.0, self.v)
        stuck_for'''
new = '''        v = max(0.0, self.v)
        self._pose_used = (x, y, yaw)
        stuck_for'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
