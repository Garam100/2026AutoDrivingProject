import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()
old = """            creep = v < 1.0 and getattr(self, 'fallback_clear', -1.0) >= 0.05
            speed = 0.6 if creep else 0.0"""
new = """            creep = v < 1.0 and getattr(self, 'fallback_clear', -1.0) >= 0.05
            speed = 0.6 if creep else 0.0
            if v > self.soft_brake_v:
                # at speed a zero command is full braking; together with steering the load transfer spins the
                # car (the usual cause is a one-tick localisation jump, not a real blockage). Ask for a bounded
                # deceleration instead (the sim's speed loop turns a step dv into about 19*dv m/s^2)
                speed = max(0.0, v - self.soft_brake_dv)"""
assert t.count(old) == 1, 'nopath'
t = t.replace(old, new)
old = "        self.ha_lookahead = float(p('ha_lookahead', 0.3).value)"
assert t.count(old) == 1
t = t.replace(old, old + "\n        self.soft_brake_v = float(p('soft_brake_v', 3.0).value)\n        self.soft_brake_dv = float(p('soft_brake_dv', 0.3).value)")
open(dst, 'w').write(t)
print('patched')
