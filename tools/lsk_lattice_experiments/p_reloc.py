p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''    def idx_of_s(self, s):'''
new = '''    def inlier_frac(self, pose, rl, al, lx, ly, lyaw):
        x, y, yaw = pose
        rl, al = rl[::4], al[::4]
        px_l = lx + rl * np.cos(al + lyaw); py_l = ly + rl * np.sin(al + lyaw)
        c, s = math.cos(yaw), math.sin(yaw)
        d, _, _ = self.edt_lookup(np.stack([x + c * px_l - s * py_l, y + s * px_l + c * py_l], axis=1))
        return float(np.mean(np.abs(d) < 0.1)) if len(d) else 0.0

    def relocalise(self, guess, rl, al, lx, ly, lyaw):
        """Local multi-start search around the guess, then Gauss-Newton from the best start."""
        best, best_f = guess, -1.0
        for dx in (-0.3, 0.0, 0.3):
            for dy in (-0.3, 0.0, 0.3):
                for dth in (-0.15, 0.0, 0.15):
                    g = (guess[0] + dx, guess[1] + dy, guess[2] + dth)
                    f = self.inlier_frac(g, rl, al, lx, ly, lyaw)
                    if f > best_f:
                        best, best_f = g, f
        pose, inl = self.scan_match(best, rl, al, lx, ly, lyaw)
        return pose, inl

    def idx_of_s(self, s):'''
assert old in t; t = t.replace(old, new, 1)
old = '''        mt = getattr(self, 'matched', None)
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
new = '''        mt = getattr(self, 'matched', None)
        R, A = rr[okm], aa[okm]
        if mt is not None:
            guess = self.propagate(mt[1:], mt[0], ts)
            (mx, my, myaw), inl = self.scan_match(guess, R, A, lx, ly, lyaw)
            if inl <= 0.7:
                (mx, my, myaw), inl = self.relocalise(guess, R, A, lx, ly, lyaw)
            if inl <= 0.7 and self.match_fail >= 5:
                # last resort: the localisation estimate, but only if it agrees with the map
                pf = self.pose_at(ts)
                if self.inlier_frac(pf, R, A, lx, ly, lyaw) > 0.6:
                    (mx, my, myaw), inl = self.scan_match(pf, R, A, lx, ly, lyaw)
        else:
            (mx, my, myaw), inl = self.relocalise(self.pose_at(ts), R, A, lx, ly, lyaw)
        if inl > 0.7:
            self.matched = (ts, mx, my, myaw); self.match_fail = 0
        else:
            self.match_fail += 1
        self.match_inl = inl'''
assert old in t; t = t.replace(old, new)
# keep using the propagated matched pose even after failures (do not fall back to an unverified estimate)
t = t.replace('''        if mt is not None and self.match_fail < 5:
            t0, pm = mt[0], mt[1:]''', '''        if mt is not None and self.match_fail < 40:
            t0, pm = mt[0], mt[1:]''')
open(p, 'w').write(t)
print('patched')
