p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''        if not found:
            target = 0.6 if getattr(self, 'fallback_clear', -1.0) >= 0.0 else 0.0
            speed = max(target, v - 7.0 / 40.0)'''
new = '''        if not found:
            # no collision-free plan: brake hard along the last plan; creep only once nearly stopped
            creep = v < 1.0 and getattr(self, 'fallback_clear', -1.0) >= 0.05
            speed = 0.6 if creep else 0.0'''
assert old in t; t = t.replace(old, new)
t = t.replace("p('w_clear', 0.3)", "p('w_clear', 0.6)")
t = t.replace("p('v_tight0', 1.2)", "p('v_tight0', 1.0)").replace("p('v_tight_gain', 25.0)", "p('v_tight_gain', 15.0)")
open(p, 'w').write(t)
print('patched')
