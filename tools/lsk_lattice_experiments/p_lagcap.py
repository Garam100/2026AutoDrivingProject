import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()
old = """        lims['vcap'] = getattr(self, 'plan_vcap', 99.0)"""
new = """        # a busy host stretches the control period (30 Hz nominal, 60-170 ms seen): obstacles and the pose
        # then reach the plan late. Keep the distance driven per control period bounded
        dt_tick = now - getattr(self, '_tick_prev', now)
        self._tick_prev = now
        if 0.0 < dt_tick < 1.0:
            self._dt_ema = 0.9 * getattr(self, '_dt_ema', 1.0 / 30.0) + 0.1 * dt_tick
        lims['lag'] = self.lag_dist / max(getattr(self, '_dt_ema', 1.0 / 30.0), 1.0 / 30.0)
        speed = min(speed, lims['lag'])
        lims['vcap'] = getattr(self, 'plan_vcap', 99.0)"""
assert t.count(old) == 1, 'vcap'
t = t.replace(old, new)
old = "        order = ['escape', 'ha', 'tight', 'vcap', 'vis', 'curv', 'raceline', 'brake']"
assert t.count(old) == 1
t = t.replace(old, "        order = ['escape', 'ha', 'tight', 'vcap', 'lag', 'vis', 'curv', 'raceline', 'brake']")
old = "        self.ha_lookahead = float(p('ha_lookahead', 0.3).value)"
assert t.count(old) == 1
t = t.replace(old, old + "\n        self.lag_dist = float(p('lag_dist', 0.3).value)   # m per control period")
open(dst, 'w').write(t)
print('patched')
