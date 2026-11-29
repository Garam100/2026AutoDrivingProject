p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
t = t.replace("p('wall_margin', 0.06)", "p('wall_margin', 0.03)")
t = t.replace("p('obs_margin', 0.03)", "p('obs_margin', 0.025)")
old = '''        else:
            # no clean path: pick the most clearance and creep
            k = int(np.argmax(np.where(bound_ok, clear, -9)))
            found = False'''
new = '''        else:
            # no clean path: largest true clearance to walls and obstacles over the whole path
            both = np.minimum(C.min(axis=1), WD.min(axis=1))
            k = int(np.argmax(both))
            found = False
            self.fallback_clear = float(both[k])'''
assert old in t; t = t.replace(old, new)
old = '''        if not found:
            speed = 0.5 if clear >= 0.0 else 0.0'''
new = '''        if not found:
            # brake progressively (about 5 m/s^2) instead of a hard stop while turning
            target = 0.6 if getattr(self, 'fallback_clear', -1.0) >= 0.0 else 0.0
            speed = max(target, v - 5.0 / 40.0)'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
