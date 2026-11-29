import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()
old = """        self.sensor = np.array([ox, oy])
        if len(hits):
            self.mem_pts = np.concatenate([self.mem_pts, hits])"""
new = """        self.sensor = np.array([ox, oy])
        # the race manager re-places the boxes every lap and the whole simulation stalls meanwhile; after
        # such a gap the remembered points belong to old boxes and to a pose that has since jumped
        gap = now - getattr(self, '_uo_prev', now)
        self._uo_prev = now
        if gap > self.mem_reset_gap and len(self.mem_pts):
            self.stats['mem_reset'] = self.stats.get('mem_reset', 0) + 1
            self.mem_pts = np.zeros((0, 2)); self.mem_t = np.zeros(0)
        # free-space carving: a remembered point the current scan sees through is gone (box moved away)
        if len(self.mem_pts) and self.mem_carve > 0.0:
            rr = np.asarray(scan.ranges, dtype=float)
            rr = np.where(np.isfinite(rr), rr, 30.0)
            rel = self.mem_pts - np.array([ox, oy])
            rm = np.hypot(rel[:, 0], rel[:, 1])
            bear = np.arctan2(rel[:, 1], rel[:, 0]) - yaw
            bear = np.arctan2(np.sin(bear), np.cos(bear))
            k = np.round((bear - scan.angle_min) / scan.angle_increment).astype(int)
            inv = (k >= 1) & (k < len(rr) - 1) & (rm < 6.0) & (self.mem_t < now - 0.2)
            kk = np.clip(k, 1, len(rr) - 2)
            seen_past = np.minimum(np.minimum(rr[kk - 1], rr[kk]), rr[kk + 1]) > rm + self.mem_carve
            gone = inv & seen_past
            if gone.any():
                self.stats['carved'] = self.stats.get('carved', 0) + int(gone.sum())
                self.mem_pts, self.mem_t = self.mem_pts[~gone], self.mem_t[~gone]
        if len(hits):
            self.mem_pts = np.concatenate([self.mem_pts, hits])"""
assert t.count(old) == 1, 'mem'
t = t.replace(old, new)
old = "        self.ha_lookahead = float(p('ha_lookahead', 0.3).value)"
assert t.count(old) == 1
t = t.replace(old, old + "\n        self.mem_carve = float(p('mem_carve', 0.25).value)\n        self.mem_reset_gap = float(p('mem_reset_gap', 0.3).value)")
open(dst, 'w').write(t)
print('patched')
