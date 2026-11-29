import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()
old = """        kappa_lim = min(kappa_max, self.a_plan / max(v, 0.5) ** 2)
        kin_ok = kap_all[:, 1:].max(axis=1) <= kappa_lim"""
new = """        # The car brakes before a corner (speed profile below, a_brake), so the curvature allowed at
        # distance s follows the speed it can have slowed to there, not the current speed: with a single
        # current-speed limit, at 8 m/s on the long straight every path into the next corner is
        # "infeasible", the plan flickers between no-path and found, and the full-brake pulses spin the car
        def kin_lim(vv):
            vs = np.sqrt(np.maximum(vv * vv - 2.0 * self.a_kin * ss, 0.25))
            return np.minimum(kappa_max, self.a_plan / np.maximum(vs, 0.5) ** 2)
        kin_ok = np.all(kap_all[:, 1:] <= kin_lim(v)[None, 1:], axis=1)"""
assert t.count(old) == 1, 'kin'
t = t.replace(old, new)
old = """                kin_t = kap_all[:, 1:].max(axis=1) <= min(kappa_max, self.a_plan / max(vt, 0.5) ** 2)"""
new = """                kin_t = np.all(kap_all[:, 1:] <= kin_lim(vt)[None, 1:], axis=1)"""
assert t.count(old) == 1, 'kin_t'
t = t.replace(old, new)
old = "        self.ha_lookahead = float(p('ha_lookahead', 0.3).value)"
assert t.count(old) == 1
t = t.replace(old, old + "\n        self.a_kin = float(p('a_kin', 5.0).value)   # deceleration assumed along a candidate path")
open(dst, 'w').write(t)
print('patched')
