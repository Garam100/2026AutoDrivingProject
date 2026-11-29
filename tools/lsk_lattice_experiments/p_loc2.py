p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
# 1. odometry prior in Gauss-Newton (pull toward the prediction; dominates only in weak directions)
old = '''            A = J.T @ J + np.diag([1e-3, 1e-3, 1e-3]); b = -J.T @ r'''
new = '''            lam = self.match_prior
            A = J.T @ J + np.diag([lam, lam, 4 * lam])
            b = -J.T @ r - np.array([lam * (x - x0p), lam * (y - y0p), 4 * lam * (yaw - yaw0p)])'''
assert old in t; t = t.replace(old, new)
old = '''        x, y, yaw = pose
        sel = slice(None, None, 3)'''
new = '''        x, y, yaw = pose
        x0p, y0p, yaw0p = pose
        sel = slice(None, None, 3)'''
assert old in t; t = t.replace(old, new)
# 2/3. tracking: no localisation fallback while tracking; relocalise only near the prediction
old = '''            if inl <= 0.7:
                (mx, my, myaw), inl = self.relocalise(guess, R, A, lx, ly, lyaw)
            if inl <= 0.7 and self.match_fail >= 5:
                # last resort: the localisation estimate, but only if it agrees with the map
                pf = self.pose_at(ts)
                if self.inlier_frac(pf, R, A, lx, ly, lyaw) > 0.6:
                    (mx, my, myaw), inl = self.scan_match(pf, R, A, lx, ly, lyaw)'''
new = '''            if inl <= 0.7:
                (mx, my, myaw), inl = self.relocalise(guess, R, A, lx, ly, lyaw)
                if math.hypot(mx - guess[0], my - guess[1]) > 0.35 or \\
                        abs(math.atan2(math.sin(myaw - guess[2]), math.cos(myaw - guess[2]))) > 0.2 or inl < 0.8:
                    inl = 0.0       # a re-found pose far from the odometry prediction is not trusted
            if inl <= 0.7 and self.match_fail >= 100:
                # lost for ~2 s: last resort, the localisation estimate if it fits the map very well
                pf = self.pose_at(ts)
                if self.inlier_frac(pf, R, A, lx, ly, lyaw) > 0.85:
                    (mx, my, myaw), inl = self.scan_match(pf, R, A, lx, ly, lyaw)'''
assert old in t; t = t.replace(old, new)
old = "        self.ha_goal = float(p('ha_goal', 3.5).value)\n"
assert old in t; t = t.replace(old, old + "        self.match_prior = float(p('match_prior', 20.0).value)\n")
# keep tracking with the propagated matched pose for as long as the matcher is not re-seeded
t = t.replace("if mt is not None and self.match_fail < 40:", "if mt is not None and self.match_fail < 150:")
open(p, 'w').write(t)
print('patched')
