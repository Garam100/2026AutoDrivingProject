p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = "CIRCLE_OFFS = np.array([0.0, 0.1, 0.2, 0.3, 0.38])"
assert old in t
t = t.replace(old, "CIRCLE_OFFS = np.array([0.0, 0.1, 0.2, 0.3])   # front reach 0.30 + 0.163 = 0.46 m")
# speed-dependent margins inside plan()
old = '''        H = max(4.0, 1.1 * v + 2.5)'''
new = '''        H = max(4.0, 1.1 * v + 2.5)
        # margins grow with speed (tracking error and the simulator's v*5 ms look-ahead grow with speed)
        wall_margin = self.wall_margin + self.margin_gain_wall * v
        obs_margin = self.obs_margin + self.margin_gain_obs * v'''
assert old in t; t = t.replace(old, new)
for a, b in [("lo = -self.DR[idx] + HALF_W + self.wall_margin", "lo = -self.DR[idx] + HALF_W + wall_margin"),
             ("hi = self.DL[idx] - HALF_W - self.wall_margin", "hi = self.DL[idx] - HALF_W - wall_margin"),
             ("wfloor = np.minimum(self.wall_margin, WD[:, :1] - 0.005)", "wfloor = np.minimum(wall_margin, WD[:, :1] - 0.005)"),
             ("bound_ok = np.all((WD >= self.wall_margin) |", "bound_ok = np.all((WD >= wall_margin) |"),
             ("floor = np.minimum(self.obs_margin, C[:, :1] - 0.005)", "floor = np.minimum(obs_margin, C[:, :1] - 0.005)"),
             ("obs_ok = np.all((C >= self.obs_margin) |", "obs_ok = np.all((C >= obs_margin) |")]:
    assert a in t, a
    t = t.replace(a, b)
t = t.replace("p('wall_margin', 0.10)", "p('wall_margin', 0.04)")
t = t.replace("        self.gate_margin = float(p('gate_margin', 0.08).value)",
              "        self.gate_margin = float(p('gate_margin', 0.08).value)\n"
              "        self.margin_gain_wall = float(p('margin_gain_wall', 0.015).value)\n"
              "        self.margin_gain_obs = float(p('margin_gain_obs', 0.01).value)")
open(p, 'w').write(t)
print('patched')
