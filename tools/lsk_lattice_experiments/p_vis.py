p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
t = t.replace("        self.use_tf_scan = bool(p('use_tf_scan', False).value)",
              "        self.use_tf_scan = bool(p('use_tf_scan', False).value)\n"
              "        self.a_vis = float(p('a_vis', 6.0).value)        # decel assumed for unseen space\n"
              "        self.vis_reserve = float(p('vis_reserve', 0.8).value)")
# visibility along the chosen path
old = '''    def idx_of_s(self, s):'''
new = '''    def visible_length(self, path, sensor):
        """Arc length along the path that the lidar can see before a mapped wall occludes it."""
        if getattr(self, 'wall_edt', None) is None or len(path) < 2:
            return 99.0
        seg = np.hypot(*np.diff(path, axis=0).T)
        arc = np.r_[0.0, np.cumsum(seg)]
        k = np.arange(1, 25) / 25.0
        for j in range(1, len(path)):
            ray = sensor[None, :] + (path[j] - sensor)[None, :] * k[:, None]
            if np.any(self.wall_dist(ray) < 0.03):
                return float(arc[j - 1])
        return float(arc[-1]) + 3.0

    def idx_of_s(self, s):'''
assert old in t; t = t.replace(old, new, 1)
old = '''        speed = float(vlim[min(len(vlim) - 1, 2)])'''
new = '''        speed = float(vlim[min(len(vlim) - 1, 2)])
        # do not outrun what the lidar can see around corners: stop within the visible stretch
        sensor = getattr(self, 'sensor', np.array([x, y]))
        vis = self.visible_length(path, sensor)
        speed = min(speed, math.sqrt(max(0.0, 2 * self.a_vis * (vis - self.vis_reserve))) + 1.0)
        self.vis_len = vis'''
assert old in t; t = t.replace(old, new)
# keep following the last valid path while braking when no path is found
old = '''        if ok.any():
            k = int(np.argmin(np.where(ok, cost, np.inf)))
            found = True'''
new = '''        if ok.any():
            k = int(np.argmin(np.where(ok, cost, np.inf)))
            found = True
            self.last_good = (time.monotonic(), self.cart(s0 + ss, D[k]))'''
assert old in t; t = t.replace(old, new)
old = '''        self.prev_target = float(TG[k])
        self.tight_k = float(self.tight[k])
        path = self.cart(s0 + ss, D[k])'''
new = '''        self.prev_target = float(TG[k])
        self.tight_k = float(self.tight[k])
        path = self.cart(s0 + ss, D[k])
        lg = getattr(self, 'last_good', None)
        if not found and lg is not None and time.monotonic() - lg[0] < 0.6:
            path = lg[1]          # brake along the last collision-free plan instead of swerving'''
assert old in t; t = t.replace(old, new)
old = '''        if not found:
            # brake progressively (about 5 m/s^2) instead of a hard stop while turning
            target = 0.6 if getattr(self, 'fallback_clear', -1.0) >= 0.0 else 0.0
            speed = max(target, v - 5.0 / 40.0)'''
new = '''        if not found:
            target = 0.6 if getattr(self, 'fallback_clear', -1.0) >= 0.0 else 0.0
            speed = max(target, v - 7.0 / 40.0)'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
