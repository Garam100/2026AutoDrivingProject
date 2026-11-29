p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
# scan callback only stores the message; matching runs at the start of every control tick so the
# (CPU-bound) timer can never starve localisation tracking
old = '''    def scan_cb(self, m):
        self.scan = m
        # localisation tracking on (almost) every scan, independent of the planner rate
'''
new = '''    def scan_cb(self, m):
        self.scan = m

    def track_scan(self, m):
        # localisation tracking on the newest scan, called from every control tick
'''
assert old in t; t = t.replace(old, new)
old = '''        self.update_obstacles(now)
'''
new = '''        tp = time.perf_counter()
        if self.scan is not None:
            self.track_scan(self.scan)
        t1 = time.perf_counter()
        self.update_obstacles(now)
        self.obstacle_outlines()
        t2 = time.perf_counter()
        self.prof = getattr(self, 'prof', np.zeros(4)) + np.array([t1 - tp, t2 - t1, 0.0, 1.0])
'''
assert old in t; t = t.replace(old, new, 1)
# the original obstacle_outlines() call right after update_obstacles in _tick is now duplicated: drop it
i = t.index('        self.prof = getattr(self')
j = t.index('        self.obstacle_outlines()\n', i)
t = t[:j] + t[j + len('        self.obstacle_outlines()\n'):]
old = '''        path, ss, idx, dk, clear, found = self.plan(x, y, yaw, v)
'''
new = '''        t3 = time.perf_counter()
        path, ss, idx, dk, clear, found = self.plan(x, y, yaw, v)
        self.prof[2] += time.perf_counter() - t3
'''
assert old in t; t = t.replace(old, new, 1)
t = t.replace("match_fail {self.match_fail} ", "match_fail {self.match_fail} prof_ms {np.round(1000 * getattr(self, 'prof', np.ones(4))[:3] / max(1.0, getattr(self, 'prof', np.ones(4))[3]), 1)} ")
open(p, 'w').write(t)
print('patched')
