p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
t = t.replace("import json, math, time\n", "import json, math, time\nfrom collections import deque\n", 1)
# pose history with stamps
old = '''    def odom_cb(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(q))
        self.v = m.twist.twist.linear.x'''
new = '''    def _push_pose(self, stamp, x, y, yaw):
        if not hasattr(self, 'pose_hist'):
            self.pose_hist = deque(maxlen=400)
        self.pose_hist.append((stamp.sec + stamp.nanosec * 1e-9, x, y, yaw))

    def pose_at(self, ts):
        """Pose interpolated at a sensor timestamp (scan and pose arrive asynchronously)."""
        h = getattr(self, 'pose_hist', None)
        if not h:
            return self.pose
        times = np.array([p[0] for p in h])
        j = int(np.searchsorted(times, ts))
        if j <= 0:
            return h[0][1:]
        if j >= len(h):
            return h[-1][1:]
        a, b = h[j - 1], h[j]
        f = (ts - a[0]) / max(b[0] - a[0], 1e-6)
        dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * dyaw)

    def odom_cb(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(q))
        self._push_pose(m.header.stamp, *self.pose)
        self.v = m.twist.twist.linear.x'''
assert old in t; t = t.replace(old, new)
old = '''    def pf_cb(self, m):
        q = m.pose.orientation
        self.pose = (m.pose.position.x, m.pose.position.y, yaw_of(q))'''
new = '''    def pf_cb(self, m):
        q = m.pose.orientation
        self.pose = (m.pose.position.x, m.pose.position.y, yaw_of(q))
        self._push_pose(m.header.stamp, *self.pose)'''
assert old in t; t = t.replace(old, new)
# use the pose at the scan time, process each scan once
old = '''        px, py, pyaw = self.pose
        lx, ly, lyaw = self.laser_off'''
new = '''        ts = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if ts == getattr(self, '_last_scan_ts', None):
            return
        self._last_scan_ts = ts
        px, py, pyaw = self.pose_at(ts)
        lx, ly, lyaw = self.laser_off'''
assert old in t; t = t.replace(old, new)
t = t.replace("& (self.wall_dist(hits) > 0.10)", "& (self.wall_dist(hits) > 0.12)")
open(p, 'w').write(t)
print('patched')
