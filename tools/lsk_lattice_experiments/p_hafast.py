import re
p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
# 1. replace the old hybrid_astar body with the grid-based progress-goal search (hafast.py)
a = t.index('    def hybrid_astar(self, x, y, yaw, goal_ahead=4.5, max_expand=6000):')
b = t.index('    # ---------- planning ----------')
new = '''    def hybrid_astar(self, x, y, yaw):
        """Forward-only Hybrid A* used only to recover when the lattice is stuck (see hafast.py)."""
        obs = getattr(self, 'obs_pts', np.zeros((0, 2)))
        mem = getattr(self, 'mem_pts', None)
        if mem is not None and len(mem):
            obs = np.concatenate([obs, mem]) if len(obs) else mem
        path, info = _hafast(x, y, yaw, self.wall_dist, obs, lambda xy: self.frenet(xy)[0],
                             lambda s: float(self.PSI[self.idx_of_s(s)]), self.L, CIRCLE_OFFS, CIRCLE_R,
                             goal_prog=self.ha_goal, margin=self.ha_margin, budget=self.ha_budget)
        self._ha_info = info
        return path

    def ha_path_blocked(self, ha, x, y):
        """True if the remaining recovery path now touches a newly seen obstacle point."""
        obs = getattr(self, 'obs_pts', np.zeros((0, 2)))
        if not len(obs):
            return False
        j0 = int(np.argmin(np.hypot(ha[:, 0] - x, ha[:, 1] - y)))
        rest = ha[j0:]
        cx = rest[:, 0:1] + CIRCLE_OFFS[None, :] * np.cos(rest[:, 2:3])
        cy = rest[:, 1:2] + CIRCLE_OFFS[None, :] * np.sin(rest[:, 2:3])
        d, _ = cKDTree(obs).query(np.stack([cx.ravel(), cy.ravel()], 1))
        return bool(np.any(d - CIRCLE_R < 0.0))

'''
t = t[:a] + new + t[b:]
# import
t = t.replace("import tf2_ros\n", "import tf2_ros\nimport os, sys\nsys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))\nfrom hafast import hybrid_astar as _hafast\n", 1)
# params
old = "        self.ha_budget = float(p('ha_budget', 0.4).value)\n"
assert old in t
t = t.replace(old, old + "        self.ha_goal = float(p('ha_goal', 3.5).value)\n        self.ha_margin = float(p('ha_margin', 0.02).value)\n        self.ha_speed = float(p('ha_speed', 1.0).value)\n", 1)
# expiry / validity of an active recovery path (path now Nx3 with heading)
old = '''        if ha is not None and (now - self.ha_time > 6.0 or np.hypot(*(ha[-1] - np.array([x, y]))) < 0.3):
            ha = self.ha_path = None'''
new = '''        if ha is not None and (now - self.ha_time > 10.0 or np.hypot(ha[-1, 0] - x, ha[-1, 1] - y) < 0.3
                               or self.ha_path_blocked(ha, x, y)):
            ha = self.ha_path = None'''
assert old in t; t = t.replace(old, new)
old = '''                self.get_logger().warn(f'hybrid A* recovery: {"found %d pts" % len(ha) if ha is not None else "none"} '
                                       f'in {(time.perf_counter() - t_ha) * 1000:.0f} ms')'''
new = '''                self.get_logger().warn(f'hybrid A* recovery: {"found %d pts" % len(ha) if ha is not None else "none"} '
                                       f'in {(time.perf_counter() - t_ha) * 1000:.0f} ms {getattr(self, "_ha_info", "")}')'''
assert old in t; t = t.replace(old, new)
old = '''            if ha is not None:
                path, found = ha, True'''
new = '''            if ha is not None:
                j0 = int(np.argmin(np.hypot(ha[:, 0] - x, ha[:, 1] - y)))
                path, found = ha[j0:, :2] if len(ha) - j0 >= 3 else ha[-3:, :2], True'''
assert old in t; t = t.replace(old, new)
old = '''        if getattr(self, 'ha_path', None) is not None:
            speed = min(speed, 0.5)'''
new = '''        if getattr(self, 'ha_path', None) is not None:
            speed = min(speed, self.ha_speed)'''
assert old in t; t = t.replace(old, new)
# follow an active recovery path even once moving (escape needs v < 0.3, so it was dropped at speed)
old = '''        elif self.escape:
            if ha is None and now - getattr(self, '_ha_try', 0.0) > 0.5:'''
new = '''        else:
            if self.escape and ha is None and now - getattr(self, '_ha_try', 0.0) > 0.5:'''
assert old in t; t = t.replace(old, new)
# snapshot: save the pose actually used for planning
t = t.replace("mem=self.mem_pts, pose=np.array(self.pose), path=path)", "mem=self.mem_pts, pose=np.array(self._pose_used), path=path)")
open(p, 'w').write(t)
print('patched')
