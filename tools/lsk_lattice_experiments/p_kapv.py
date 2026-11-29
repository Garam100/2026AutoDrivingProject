p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = "        kin_ok = kap_all[:, 1:].max(axis=1) <= kappa_max"
new = '''        # friction: a path driven at the current speed must stay below a_plan lateral acceleration
        kappa_lim = min(kappa_max, self.a_plan / max(v, 0.5) ** 2)
        kin_ok = kap_all[:, 1:].max(axis=1) <= kappa_lim'''
assert old in t; t = t.replace(old, new)
t = t.replace("        self.escape = False", "        self.escape = False\n        self.a_plan = float(p('a_plan', 7.0).value)", 1)
open(p, 'w').write(t)
print('patched')
