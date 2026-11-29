p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''        WD = self.wall_dist(cen_all.reshape(-1, 2)).reshape(len(D), n, len(CIRCLE_OFFS)).min(axis=2) - CIRCLE_R'''
new = '''        WD = self.wall_dist(cen_all.reshape(-1, 2)).reshape(len(D), n, len(CIRCLE_OFFS)).min(axis=2) - CIRCLE_R
        # kinematic feasibility: max steering 0.419 rad on a 0.33 m wheelbase -> |kappa| <= 1.35 1/m
        kap_all = np.abs(np.gradient(np.unwrap(hd_all, axis=1), axis=1)) / max(ss[1] - ss[0], 1e-3)
        kin_ok = kap_all[:, 1:].max(axis=1) <= self.kappa_max'''
assert old in t; t = t.replace(old, new)
t = t.replace("        bound_ok = np.all((WD >= self.wall_margin) | ((ss[None, :] < 0.8) & (WD >= wfloor)), axis=1)",
              "        bound_ok = np.all((WD >= self.wall_margin) | ((ss[None, :] < 0.8) & (WD >= wfloor)), axis=1) & kin_ok")
old = '''            both = np.minimum(C.min(axis=1), WD.min(axis=1))
            k = int(np.argmax(both))'''
new = '''            both = np.minimum(C.min(axis=1), WD.min(axis=1))
            both = np.where(kin_ok, both, -9.0)
            k = int(np.argmax(both))'''
assert old in t; t = t.replace(old, new)
t = t.replace("        self.use_tf_scan = bool(p('use_tf_scan', False).value)",
              "        self.use_tf_scan = bool(p('use_tf_scan', False).value)\n        self.kappa_max = float(p('kappa_max', 1.2).value)")
open(p, 'w').write(t)
print('patched')
