p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
# 1) pose_at reports how far the nearest pose sample is from the scan time
old = '''    def pose_at(self, ts):
        """Pose interpolated at a sensor timestamp (scan and pose arrive asynchronously)."""
        h = getattr(self, 'pose_hist', None)
        if not h:
            return self.pose'''
new = '''    def pose_gap(self, ts):
        """Time from the scan stamp to the nearest pose sample (large -> interpolation unreliable)."""
        h = getattr(self, 'pose_hist', None)
        if not h:
            return 9.0
        times = np.array([p[0] for p in h])
        j = int(np.searchsorted(times, ts))
        if 0 < j < len(h):
            return 0.0 if times[j] - times[j - 1] < 0.05 else min(ts - times[j - 1], times[j] - ts)
        return float(np.min(np.abs(times - ts)))

    def pose_at(self, ts):
        """Pose interpolated at a sensor timestamp (scan and pose arrive asynchronously)."""
        h = getattr(self, 'pose_hist', None)
        if not h:
            return self.pose'''
assert old in t; t = t.replace(old, new)
old = '''        ts = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if ts == getattr(self, '_last_scan_ts', None):
            return
        self._last_scan_ts = ts'''
new = '''        ts = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if ts == getattr(self, '_last_scan_ts', None):
            return
        self._last_scan_ts = ts
        if self.pose_gap(ts) > self.max_pose_gap:
            self.stats['skipped_scans'] = self.stats.get('skipped_scans', 0) + 1
            return            # only scans with a pose sample close in time feed the obstacle memory'''
assert old in t; t = t.replace(old, new)
# 2) clusters larger than any box are not obstacles
old = '''        if np.hypot(*ext) > 1.5 * side * 1.42:
            # too large for one box: a wall-hugging streak is localisation smear of a mapped
            # wall (boxes are placed >= 0.15 m from walls); anything else keeps its raw points
            if np.median(self.wall_dist(pts)) < 0.35:
                return None
            return pts'''
new = '''        if np.hypot(*ext) > self.max_cluster:
            # every obstacle is one known-size box (diagonal 0.42 m) and boxes are >= 0.5 m apart:
            # a longer streak is a mapped wall smeared by pose error, not an obstacle
            return None'''
assert old in t; t = t.replace(old, new)
t = t.replace("        self.gate_margin = float(p('gate_margin', 0.08).value)",
              "        self.gate_margin = float(p('gate_margin', 0.08).value)\n"
              "        self.max_pose_gap = float(p('max_pose_gap', 0.02).value)\n"
              "        self.max_cluster = float(p('max_cluster', 0.6).value)")
t = t.replace("self.get_logger().info(f\"ticks {self.stats['ticks']} no_path {self.stats['no_path']} \"",
              "self.get_logger().info(f\"skipped_scans {self.stats.get('skipped_scans', 0)} ticks {self.stats['ticks']} no_path {self.stats['no_path']} \"")
open(p, 'w').write(t)
print('patched')
