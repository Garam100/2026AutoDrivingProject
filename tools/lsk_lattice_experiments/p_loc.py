p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
# odometry pose integration between scans (speed + yaw rate)
old = '''    def predicted_pose(self):'''
new = '''    def propagate(self, pose, t_from, t_to):
        dt = min(max(t_to - t_from, 0.0), 0.3)
        x, y, yaw = pose
        v, wz = self.v, getattr(self, 'wz', 0.0)
        n = 5
        for _ in range(n):
            ym = yaw + 0.5 * wz * dt / n
            x += v * math.cos(ym) * dt / n; y += v * math.sin(ym) * dt / n
            yaw += wz * dt / n
        return (x, y, yaw)

    def predicted_pose(self):'''
assert old in t; t = t.replace(old, new, 1)
# scan-to-map tracking: start from the tracked pose (propagated) instead of the delayed PF pose
old = '''            if self.use_scan_match and getattr(self, 'wall_edt', None) is not None:
                rr = np.asarray(scan.ranges, dtype=float)
                aa = scan.angle_min + np.arange(len(rr)) * scan.angle_increment
                okm = np.isfinite(rr) & (rr > 0.1) & (rr < 8.0)
                (px, py, pyaw), inl = self.scan_match((px, py, pyaw), rr[okm], aa[okm], lx, ly, lyaw)
                if inl > 0.6:
                    self.matched = (ts, px, py, pyaw)       # corrected pose at the scan time
                self.match_inl = inl'''
new = '''            if self.use_scan_match and getattr(self, 'wall_edt', None) is not None:
                rr = np.asarray(scan.ranges, dtype=float)
                aa = scan.angle_min + np.arange(len(rr)) * scan.angle_increment
                okm = np.isfinite(rr) & (rr > 0.1) & (rr < 8.0)
                mt = getattr(self, 'matched', None)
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
assert old in t; t = t.replace(old, new)
# scans are needed for tracking even if the PF pose is not close in time
old = '''        if self.pose_gap(ts) > self.max_pose_gap:
            self.stats['skipped_scans'] = self.stats.get('skipped_scans', 0) + 1
            return            # only scans with a pose sample close in time feed the obstacle memory'''
new = '''        tracking = (self.use_scan_match and getattr(self, 'matched', None) is not None and self.match_fail < 5)
        if not tracking and self.pose_gap(ts) > self.max_pose_gap:
            self.stats['skipped_scans'] = self.stats.get('skipped_scans', 0) + 1
            return            # only scans with a pose sample close in time feed the obstacle memory'''
assert old in t; t = t.replace(old, new)
# current pose: newest matched pose propagated to now (fall back to the PF estimate)
old = '''        t0 = self.pose_meas_t
        mt = getattr(self, 'matched', None)
        if mt is not None and mt[0] >= t0 - 0.05:
            t0, pm = mt[0], mt[1:]'''
new = '''        t0 = self.pose_meas_t
        mt = getattr(self, 'matched', None)
        if mt is not None and self.match_fail < 5:
            t0, pm = mt[0], mt[1:]'''
assert old in t; t = t.replace(old, new)
t = t.replace("        self.use_scan_match = bool(p('use_scan_match', True).value)\n",
              "        self.use_scan_match = bool(p('use_scan_match', True).value)\n        self.match_fail = 0\n", 1)
# scans are processed in update_obstacles only when a pose exists: allow tracking from tick
open(p, 'w').write(t)
print('patched')
