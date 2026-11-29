p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = """        speed = float(vlim[min(len(vlim) - 1, 2)])
        # do not outrun what the lidar can see around corners: stop within the visible stretch
        sensor = getattr(self, 'sensor', np.array([x, y]))
        vis = self.visible_length(path, sensor)
        speed = min(speed, math.sqrt(max(0.0, 2 * self.a_vis * (vis - self.vis_reserve))) + 1.0)
        self.vis_len = vis
        speed = min(speed, getattr(self, 'plan_vcap', 99.0))
        if self.escape and found:
            speed = min(speed, 0.4)
        if getattr(self, 'ha_path', None) is not None:
            speed = min(speed, self.ha_speed)
        # tight gap ahead (obstacle or wall within a few cm): drive through slowly and precisely
        speed = min(speed, self.v_tight0 + self.v_tight_gain * max(0.0, self.tight_k))"""
new = """        speed = float(vlim[min(len(vlim) - 1, 2)])
        # development diagnostics: which limit sets the speed (logged in the trace)
        j2 = min(len(vlim) - 1, 2)
        v_rl = float(self.VX[idx[min(j2, len(idx) - 1)]] * self.speed_scale)
        v_cv = float(math.sqrt(self.a_lat / max(kap[min(j2, len(kap) - 1)], 1e-3))) if len(kap) else 99.0
        lims = {'raceline': v_rl, 'curv': v_cv, 'brake': speed}
        # do not outrun what the lidar can see around corners: stop within the visible stretch
        sensor = getattr(self, 'sensor', np.array([x, y]))
        vis = self.visible_length(path, sensor)
        lims['vis'] = math.sqrt(max(0.0, 2 * self.a_vis * (vis - self.vis_reserve))) + 1.0
        speed = min(speed, lims['vis'])
        self.vis_len = vis
        lims['vcap'] = getattr(self, 'plan_vcap', 99.0)
        speed = min(speed, lims['vcap'])
        if self.escape and found:
            lims['escape'] = 0.4
            speed = min(speed, 0.4)
        if getattr(self, 'ha_path', None) is not None:
            lims['ha'] = self.ha_speed
            speed = min(speed, self.ha_speed)
        # tight gap ahead (obstacle or wall within a few cm): drive through slowly and precisely
        lims['tight'] = self.v_tight0 + self.v_tight_gain * max(0.0, self.tight_k)
        speed = min(speed, lims['tight'])
        order = ['escape', 'ha', 'tight', 'vcap', 'vis', 'curv', 'raceline', 'brake']
        self.lim_name = min(order, key=lambda k: (lims.get(k, 99.0), order.index(k)))"""
assert t.count(old) == 1, 'speed block'
t = t.replace(old, new)
old = "pos_err,yaw_err\\n')"
assert t.count(old) == 1, 'header'
t = t.replace(old, "pos_err,yaw_err,lim\\n')")
old = "{self._pose_err()}\\n\")"
assert t.count(old) == 1, 'row'
t = t.replace(old, "{self._pose_err()},{'nopath' if not found else getattr(self, 'lim_name', '')}\\n\")")
open(p, 'w').write(t)
print('patched')
