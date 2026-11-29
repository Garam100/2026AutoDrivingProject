import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()
old = """        lims['vcap'] = getattr(self, 'plan_vcap', 99.0)"""
new = """        # The race manager re-places the obstacles every lap; the whole simulation stalls for about a second
        # while it does, the pose jumps when it resumes, and a new box may now stand a few metres ahead.
        # Any long gap in the control loop is treated like that: drive slowly until the picture settles
        gap = now - getattr(self, '_tick_prev', now)
        self._tick_prev = now
        if gap > self.stall_dt:
            self._caution_until = now + self.stall_hold
            self.stats['stall_caution'] = self.stats.get('stall_caution', 0) + 1
        if now < getattr(self, '_caution_until', 0.0):
            lims['stall'] = self.stall_v
            speed = min(speed, self.stall_v)
        lims['vcap'] = getattr(self, 'plan_vcap', 99.0)"""
assert t.count(old) == 1, 'vcap'
t = t.replace(old, new)
old = "        order = ['escape', 'ha', 'tight', 'vcap', 'vis', 'curv', 'raceline', 'brake']"
assert t.count(old) == 1
t = t.replace(old, "        order = ['escape', 'ha', 'tight', 'stall', 'vcap', 'vis', 'curv', 'raceline', 'brake']")
old = "        self.ha_lookahead = float(p('ha_lookahead', 0.3).value)"
assert t.count(old) == 1
t = t.replace(old, old + "\n        self.stall_dt = float(p('stall_dt', 0.3).value)\n        self.stall_hold = float(p('stall_hold', 1.5).value)\n        self.stall_v = float(p('stall_v', 4.0).value)")
open(dst, 'w').write(t)
print('patched')
