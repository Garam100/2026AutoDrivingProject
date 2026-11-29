p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''    def scan_cb(self, m):
        self.scan = m'''
new = '''    def scan_cb(self, m):
        self.scan = m
        # localisation tracking on (almost) every scan, independent of the planner rate
        if self.pose_source == 'gt' or not self.use_scan_match or getattr(self, 'wall_edt', None) is None \\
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
        if mt is not None and self.match_fail < 5:
            guess = self.propagate(mt[1:], mt[0], ts)
        else:
            guess = self.pose_at(ts)
        (mx, my, myaw), inl = self.scan_match(guess, rr[okm], aa[okm], lx, ly, lyaw)
        if inl > 0.7:
            self.matched = (ts, mx, my, myaw); self.match_fail = 0
        else:
            self.match_fail += 1
        self.match_inl = inl'''
assert old in t; t = t.replace(old, new)
# update_obstacles: reuse the matched pose of this scan instead of matching again
old = '''                mt = getattr(self, 'matched', None)
                if mt is not None and self.match_fail < 5:
                    guess = self.propagate(mt[1:], mt[0], ts)     # track from the last matched pose
                else:
                    guess = (px, py, pyaw)                         # (re)initialise from the localisation
                (mx, my, myaw), inl = self.scan_match(guess, rr[okm], aa[okm], lx, ly, lyaw)
                if inl > 0.7:
                    self.matched = (ts, mx, my, myaw)       # corrected pose at the scan time
                    self.match_fail = 0
                    px, py, pyaw = mx, my, myaw
                else:
                    self.match_fail += 1
                self.match_inl = inl'''
new = '''                mt = getattr(self, 'matched', None)
                if mt is not None and self.match_fail < 5:
                    px, py, pyaw = self.propagate(mt[1:], mt[0], ts)   # matched in scan_cb (same or newer scan)'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
