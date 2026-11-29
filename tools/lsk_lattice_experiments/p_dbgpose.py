p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''    def report(self):'''
new = '''    def report(self):
        if self.pose_source != 'gt':
            f = lambda q: 'None' if q is None else '(%.2f,%.2f,%.2f)' % tuple(q[-3:])
            now = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info(
                f"POSE pf={f(getattr(self, 'pose_meas', None))} pf_t={getattr(self, 'pose_meas_t', 0) - now:+.3f} "
                f"match={f(getattr(self, 'matched', None))} match_t={(getattr(self, 'matched', (now,))[0]) - now:+.3f} "
                f"used={f(getattr(self, '_pose_used', None))} gt={f(getattr(self, '_gt_dbg', None))} "
                f"inl={getattr(self, 'match_inl', -1):.2f} scan_t={getattr(self, '_last_scan_ts', now) - now:+.3f}")'''
assert old in t; t = t.replace(old, new, 1)
open(p, 'w').write(t)
print('patched')
