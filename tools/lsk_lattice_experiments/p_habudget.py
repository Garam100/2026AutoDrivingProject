p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''        start = (x, y, yaw)
        openq = [(h(x, y), 0.0, start, None)]'''
new = '''        start = (x, y, yaw)
        t_start = time.perf_counter()
        openq = [(h(x, y), 0.0, start, None)]'''
assert old in t; t = t.replace(old, new)
old = '''        while openq and n < max_expand:'''
new = '''        while openq and n < max_expand and time.perf_counter() - t_start < self.ha_budget:'''
assert old in t; t = t.replace(old, new)
old = '''            if ha is None and now - getattr(self, '_ha_try', 0.0) > 1.0:
                self._ha_try = now'''
new = '''            if ha is None and now - getattr(self, '_ha_try', 0.0) > 0.5:
                self._ha_try = now
                stop = AckermannDriveStamped(); stop.drive.speed = 0.0   # hold still while searching
                self.drive_pub.publish(stop)'''
assert old in t; t = t.replace(old, new)
t = t.replace("        self.match_fail = 0\n", "        self.match_fail = 0\n        self.ha_budget = float(p('ha_budget', 0.15).value)\n", 1)
open(p, 'w').write(t)
print('patched')
