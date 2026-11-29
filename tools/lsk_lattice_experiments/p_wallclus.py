p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
t = t.replace("inside = (d < self.DL[i] + 0.3) & (d > -self.DR[i] - 0.3) & (wdh > 0.12)",
              "inside = (d < self.DL[i] + 0.3) & (d > -self.DR[i] - 0.3) & (wdh > 0.14)")
old = '''        if np.hypot(*ext) > 1.5 * side * 1.42:       # too large for one box: keep raw points
            return pts'''
new = '''        if np.hypot(*ext) > 1.5 * side * 1.42:
            # too large for one box: a wall-hugging streak is localisation smear of a mapped
            # wall (boxes are placed >= 0.15 m from walls); anything else keeps its raw points
            if np.median(self.wall_dist(pts)) < 0.35:
                return None
            return pts'''
assert old in t; t = t.replace(old, new)
t = t.replace("        ss = np.arange(0.0, H + 1e-9, 0.15)\n", "        ss = np.arange(0.0, H + 1e-9, 0.2)\n")
t = t.replace("/ 0.0225\n        cost", "/ 0.04\n        cost")
t = t.replace("kap = np.abs(np.gradient(hd) / 0.15)", "kap = np.abs(np.gradient(hd) / 0.2)")
t = t.replace("2 * self.a_brake * 0.15))", "2 * self.a_brake * 0.2))")
open(p, 'w').write(t)
print('patched', t.count('np.arange(0.0, H + 1e-9, 0.2)'))
