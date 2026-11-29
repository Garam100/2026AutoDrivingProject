p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
t = t.replace("p('second_targets', [0.0, -0.3, 0.3])", "p('second_targets', [0.0])")
t = t.replace("import json, math, time\n", "import json, math, time, heapq\n", 1)
# Hybrid A* recovery planner
old = '''    # ---------- planning ----------'''
new = '''    def footprint_free(self, x, y, th, otree, margin=0.01):
        cx = x + CIRCLE_OFFS * math.cos(th); cy = y + CIRCLE_OFFS * math.sin(th)
        pts = np.stack([cx, cy], axis=1)
        if np.any(self.wall_dist(pts) - CIRCLE_R < margin):
            return False
        if otree is not None:
            d, _ = otree.query(pts)
            if np.any(d - CIRCLE_R < margin):
                return False
        return True

    def hybrid_astar(self, x, y, yaw, goal_ahead=4.5, max_expand=6000):
        """Forward-only Hybrid A* (kinematic bicycle) used only to recover when the lattice is stuck.

        After the PythonRobotics HybridAStar idea (A. Sakai); reduced, forward-only, written here.
        Goal: any pose on the raceline 3..goal_ahead m ahead with heading close to the raceline.
        """
        obs = getattr(self, 'obs_pts', np.zeros((0, 2)))
        otree = cKDTree(obs) if len(obs) else None
        s0, _, _ = self.frenet(np.array([[x, y]]))
        s0 = float(s0[0])
        gs = np.arange(3.0, goal_ahead + 1e-9, 0.25) + s0
        gi = self.idx_of_s(gs)
        gxy = self.X[gi]; gpsi = self.PSI[gi]
        gtree = cKDTree(gxy)
        step, res_xy, res_th = 0.15, 0.1, math.radians(7.5)
        steers = [-0.41, -0.25, -0.1, 0.0, 0.1, 0.25, 0.41]

        def key(px, py, pth):
            return (int(round(px / res_xy)), int(round(py / res_xy)), int(round(pth / res_th)) % int(round(2 * math.pi / res_th)))

        def h(px, py):
            return float(gtree.query([px, py])[0])

        start = (x, y, yaw)
        openq = [(h(x, y), 0.0, start, None)]
        parents = {}
        seen = set()
        n = 0
        while openq and n < max_expand:
            f, g, node, parent = heapq.heappop(openq)
            k = key(*node)
            if k in seen:
                continue
            seen.add(k); parents[k] = (node, parent); n += 1
            px, py, pth = node
            dist, j = gtree.query([px, py])
            dpsi = abs(math.atan2(math.sin(pth - gpsi[j]), math.cos(pth - gpsi[j])))
            if dist < 0.25 and dpsi < 0.6 and g > 2.0:
                path = []
                cur = k
                while cur is not None:
                    nd, par = parents[cur]
                    path.append(nd[:2]); cur = par
                return np.array(path[::-1])
            for st in steers:
                nth = pth + step * math.tan(st) / WHEELBASE
                nx = px + step * math.cos(nth); ny = py + step * math.sin(nth)
                if key(nx, ny, nth) in seen or not self.footprint_free(nx, ny, nth, otree):
                    continue
                ng = g + step + 0.02 * abs(st)
                heapq.heappush(openq, (ng + 1.2 * h(nx, ny), ng, (nx, ny, nth), k))
        return None

    # ---------- planning ----------'''
assert old in t; t = t.replace(old, new)
# use it in escape mode when the lattice has no path
old = '''        stuck_for = now - getattr(self, '_last_found', now)
        self.escape = (v < 0.3 and stuck_for > 0.5)
        path, ss, idx, dk, clear, found = self.plan(x, y, yaw, v)
        if found:
            self._last_found = now'''
new = '''        stuck_for = now - getattr(self, '_last_found', now)
        self.escape = (v < 0.3 and stuck_for > 0.5)
        ha = getattr(self, 'ha_path', None)
        if ha is not None and (now - self.ha_time > 6.0 or np.hypot(*(ha[-1] - np.array([x, y]))) < 0.3):
            ha = self.ha_path = None
        path, ss, idx, dk, clear, found = self.plan(x, y, yaw, v)
        if found:
            self._last_found = now
            self.ha_path = None
        elif self.escape:
            if ha is None and now - getattr(self, '_ha_try', 0.0) > 1.0:
                self._ha_try = now
                t_ha = time.perf_counter()
                ha = self.hybrid_astar(x, y, yaw)
                self.get_logger().warn(f'hybrid A* recovery: {"found %d pts" % len(ha) if ha is not None else "none"} '
                                       f'in {(time.perf_counter() - t_ha) * 1000:.0f} ms')
                if ha is not None:
                    self.ha_path, self.ha_time = ha, now
            if ha is not None:
                path, found = ha, True
                self.recovering = True'''
assert old in t; t = t.replace(old, new)
# drive the recovery path slowly
old = '''        if self.escape and found:
            speed = min(speed, 0.4)'''
new = '''        if self.escape and found:
            speed = min(speed, 0.4)
        if getattr(self, 'ha_path', None) is not None:
            speed = min(speed, 0.5)'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
