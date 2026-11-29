p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
t = t.replace("p('wall_margin', 0.03)", "p('wall_margin', 0.05)")
old = '''        Ld = max(self.la_min, min(2.4, self.la_min + self.la_gain * v))'''
new = '''        Ld = max(self.la_min, min(2.4, self.la_min + self.la_gain * v))
        # regulated pure pursuit idea: on a tight path shorten the lookahead so the
        # chord does not cut the corner (about half the local turning radius)
        kmax = float(np.max(kap[:max(2, int(2.0 / 0.2))])) if len(kap) else 0.0
        if kmax > 1e-3:
            Ld = max(0.35, min(Ld, 0.6 / kmax))'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
