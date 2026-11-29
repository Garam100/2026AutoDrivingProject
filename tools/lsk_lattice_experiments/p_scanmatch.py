p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
# gradient of the distance transform for Gauss-Newton scan matching
old = '''        self.wall_edt = distance_transform_edt(~occ) * res   # metres to the nearest occupied map cell'''
new = '''        self.wall_edt = distance_transform_edt(~occ) * res   # metres to the nearest occupied map cell
        gy, gx = np.gradient(self.wall_edt)
        self.edt_gx, self.edt_gy = gx / res, -gy / res          # d(dist)/dx, d(dist)/dy in map axes (rows go -y)'''
assert old in t; t = t.replace(old, new)
old = '''    def idx_of_s(self, s):'''
new = '''    def edt_lookup(self, xy):
        res, ox, oy, H, W = self.map_meta
        c = np.clip(((xy[:, 0] - ox) / res).astype(int), 0, W - 1)
        r = np.clip(H - 1 - ((xy[:, 1] - oy) / res).astype(int), 0, H - 1)
        return self.wall_edt[r, c], self.edt_gx[r, c], self.edt_gy[r, c]

    def scan_match(self, pose, rl, al, lx, ly, lyaw):
        """Refine (x, y, yaw) so lidar hits fall on mapped walls (Gauss-Newton on the distance map).

        rl, al: ranges and beam angles in the laser frame. Hits farther than 0.25 m from any wall
        (obstacles, outliers) are ignored. Returns the refined pose and the inlier fraction.
        """
        x, y, yaw = pose
        sel = slice(None, None, 3)
        rl, al = rl[sel], al[sel]
        px_l = lx + rl * np.cos(al + lyaw); py_l = ly + rl * np.sin(al + lyaw)   # points in base frame
        inl = 0.0
        for _ in range(6):
            c, s = math.cos(yaw), math.sin(yaw)
            mx = x + c * px_l - s * py_l; my = y + s * px_l + c * py_l
            d, gx, gy = self.edt_lookup(np.stack([mx, my], axis=1))
            m = d < 0.25
            inl = float(m.mean()) if len(m) else 0.0
            if m.sum() < 30:
                break
            dmx_dth = -s * px_l - c * py_l; dmy_dth = c * px_l - s * py_l
            J = np.stack([gx, gy, gx * dmx_dth + gy * dmy_dth], axis=1)[m]
            r = d[m]
            A = J.T @ J + np.diag([1e-3, 1e-3, 1e-3]); b = -J.T @ r
            dx = np.linalg.solve(A, b)
            dx = np.clip(dx, [-0.1, -0.1, -0.05], [0.1, 0.1, 0.05])
            x, y, yaw = x + dx[0], y + dx[1], yaw + dx[2]
            if abs(dx[0]) + abs(dx[1]) < 0.002 and abs(dx[2]) < 0.002:
                break
        return (x, y, yaw), inl

    def idx_of_s(self, s):'''
assert old in t; t = t.replace(old, new, 1)
# use the matcher in update_obstacles (pf mode): refine the scan-time pose, store it as the correction
old = '''        else:
            px, py, pyaw = self.pose_at(ts)
            lx, ly, lyaw = self.laser_off
            ox = px + math.cos(pyaw) * lx - math.sin(pyaw) * ly
            oy = py + math.sin(pyaw) * lx + math.cos(pyaw) * ly
            yaw = pyaw + lyaw'''
new = '''        else:
            px, py, pyaw = self.pose_at(ts)
            lx, ly, lyaw = self.laser_off
            if self.use_scan_match and getattr(self, 'wall_edt', None) is not None:
                rr = np.asarray(scan.ranges, dtype=float)
                aa = scan.angle_min + np.arange(len(rr)) * scan.angle_increment
                okm = np.isfinite(rr) & (rr > 0.1) & (rr < 8.0)
                (px, py, pyaw), inl = self.scan_match((px, py, pyaw), rr[okm], aa[okm], lx, ly, lyaw)
                if inl > 0.6:
                    self.matched = (ts, px, py, pyaw)       # corrected pose at the scan time
                self.match_inl = inl
            ox = px + math.cos(pyaw) * lx - math.sin(pyaw) * ly
            oy = py + math.sin(pyaw) * lx + math.cos(pyaw) * ly
            yaw = pyaw + lyaw'''
assert old in t; t = t.replace(old, new)
# predicted pose starts from the newest of (pf measurement, scan-matched pose)
old = '''        pm = getattr(self, 'pose_meas', None)
        if pm is None:
            return self.pose
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = min(max(now - self.pose_meas_t, 0.0), 0.3)
        x, y, yaw = pm'''
new = '''        pm = getattr(self, 'pose_meas', None)
        if pm is None:
            return self.pose
        now = self.get_clock().now().nanoseconds * 1e-9
        t0 = self.pose_meas_t
        mt = getattr(self, 'matched', None)
        if mt is not None and mt[0] >= t0 - 0.05:
            t0, pm = mt[0], mt[1:]
        dt = min(max(now - t0, 0.0), 0.3)
        x, y, yaw = pm'''
assert old in t; t = t.replace(old, new)
t = t.replace("        self.escape = False\n", "        self.escape = False\n        self.use_scan_match = bool(p('use_scan_match', True).value)\n", 1)
open(p, 'w').write(t)
print('patched')
