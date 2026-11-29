import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()
old = """        # pure pursuit
        Ld = max(self.la_min, min(2.4, self.la_min + self.la_gain * v))"""
new = """        if v > self.soft_brake_v:
            # at speed a large drop of the speed command is full braking; together with steering the load
            # transfer spins the car (seen at the end of the long straight). Ask for a bounded deceleration
            # (the sim's speed loop turns a step dv into about 19*dv m/s^2)
            speed = max(speed, v - self.soft_brake_dv)
        # pure pursuit
        Ld = max(self.la_min, min(2.4, self.la_min + self.la_gain * v))"""
assert t.count(old) == 1, 'pp'
t = t.replace(old, new)
old = "        self.ha_lookahead = float(p('ha_lookahead', 0.3).value)"
assert t.count(old) == 1
t = t.replace(old, old + "\n        self.soft_brake_v = float(p('soft_brake_v', 3.0).value)\n        self.soft_brake_dv = float(p('soft_brake_dv', 0.35).value)")
open(dst, 'w').write(t)
print('patched')
