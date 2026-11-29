p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = """    def pf_cb(self, m):
        q = m.pose.orientation
        self.pose_meas = (m.pose.position.x, m.pose.position.y, yaw_of(q))
        self.pose_meas_t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.pose = self.pose_meas
        self._push_pose(m.header.stamp, *self.pose_meas)
        self.pose_frame = m.header.frame_id"""
new = """    def pf_cb(self, m):
        q = m.pose.orientation
        meas = (m.pose.position.x, m.pose.position.y, yaw_of(q))
        tm = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        prev = getattr(self, 'pose_meas', None)
        if self.pose_alpha < 1.0 and prev is not None and 0.0 <= tm - self.pose_meas_t < 0.3:
            # complementary filter: odometry carries the pose between estimates, each particle-filter
            # estimate pulls it part of the way. A single estimate far from the prediction is a jump of
            # the particle mean (the filter is briefly bimodal) and is held back unless it persists.
            px, py, pyaw = self.propagate(prev, self.pose_meas_t, tm)
            ex, ey = meas[0] - px, meas[1] - py
            eyaw = math.atan2(math.sin(meas[2] - pyaw), math.cos(meas[2] - pyaw))
            if math.hypot(ex, ey) > self.pose_jump and getattr(self, '_jumps', 0) < 2:
                self._jumps = getattr(self, '_jumps', 0) + 1
                self.stats['pose_jumps'] = self.stats.get('pose_jumps', 0) + 1
                a = 0.0
            else:
                self._jumps = 0
                a = 1.0 if math.hypot(ex, ey) > self.pose_jump else self.pose_alpha
            meas = (px + a * ex, py + a * ey, pyaw + a * eyaw)
        self.pose_meas = meas
        self.pose_meas_t = tm
        self.pose = self.pose_meas
        self._push_pose(m.header.stamp, *self.pose_meas)
        self.pose_frame = m.header.frame_id"""
assert t.count(old) == 1, 'pf_cb'
t = t.replace(old, new)
old = "        self.a_steer_cap = float(p('a_steer_cap', 11.0).value)"
assert t.count(old) == 1
t = t.replace(old, old + """
        self.pose_alpha = float(p('pose_alpha', 0.5).value)   # 1.0 = use every estimate as is
        self.pose_jump = float(p('pose_jump', 0.35).value)""")
open(p, 'w').write(t)
print('patched')
