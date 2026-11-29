p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = """        steer = max(-MAX_STEER, min(MAX_STEER, steer))
"""
new = """        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        if getattr(self, 'ha_path', None) is not None and speed > 0.0:
            # recovery paths run close to walls and to boxes only partly seen around the corner: check
            # where the car will actually go with this steering command (not the planned path) over the
            # next half metre, and stop and re-plan if the body would touch anything
            if not self.arc_clear(x, y, yaw, steer, self.ha_guard_len, self.ha_guard_margin):
                speed = 0.0
                self.ha_path = None
                self._ha_try = 0.0
                self.stats['ha_guard'] = self.stats.get('ha_guard', 0) + 1
"""
assert t.count(old) == 1, 'steer'
t = t.replace(old, new)
old = """    def ha_path_blocked(self, ha, x, y, yaw):"""
new = """    def arc_clear(self, x, y, yaw, steer, length, margin):
        \"\"\"Body circles along the constant-steering arc from the current pose stay clear of walls and obstacles.\"\"\"
        k = math.tan(steer) / WHEELBASE
        s = np.arange(0.05, length + 1e-9, 0.05)
        if abs(k) < 1e-4:
            px, py, ph = x + s * math.cos(yaw), y + s * math.sin(yaw), np.full(len(s), yaw)
        else:
            ph = yaw + k * s
            px = x + (np.sin(ph) - math.sin(yaw)) / k
            py = y - (np.cos(ph) - math.cos(yaw)) / k
        cx = (px[:, None] + CIRCLE_OFFS[None, :] * np.cos(ph)[:, None]).ravel()
        cy = (py[:, None] + CIRCLE_OFFS[None, :] * np.sin(ph)[:, None]).ravel()
        c = np.stack([cx, cy], 1)
        if np.any(self.wall_dist(c) - CIRCLE_R < margin):
            return False
        obs = self.obs_outside_body(x, y, yaw)
        if len(obs):
            d, _ = cKDTree(obs).query(c)
            if np.any(d - CIRCLE_R < margin):
                return False
        return True

    def ha_path_blocked(self, ha, x, y, yaw):"""
assert t.count(old) == 1, 'blocked'
t = t.replace(old, new)
old = "        self.ha_lookahead = float(p('ha_lookahead', 0.3).value)"
assert t.count(old) == 1
t = t.replace(old, old + """
        self.ha_guard_len = float(p('ha_guard_len', 0.5).value)
        self.ha_guard_margin = float(p('ha_guard_margin', 0.01).value)""")
open(p, 'w').write(t)
print('patched')
