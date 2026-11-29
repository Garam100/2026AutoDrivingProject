p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''        self.DL, self.DR = self._map_bounds(np.array([q['d_left'] for q in w]), np.array([q['d_right'] for q in w]))'''
new = '''        # raceline-file bounds: the race manager only places boxes inside them (minus its wall margin)
        self.DLwp = np.array([q['d_left'] for q in w]); self.DRwp = np.array([q['d_right'] for q in w])
        self.DL, self.DR = self._map_bounds(self.DLwp, self.DRwp)'''
assert old in t; t = t.replace(old, new)
old = '''        inside = (d < self.DL[i] + 0.3) & (d > -self.DR[i] - 0.3) & (wdh > 0.14)'''
new = '''        # obstacle candidates: inside the placement corridor and away from mapped walls
        inside = (d < self.DLwp[i] - self.gate_margin) & (d > -self.DRwp[i] + self.gate_margin) & (wdh > 0.10)'''
assert old in t; t = t.replace(old, new)
t = t.replace("        self.kappa_max = float(p('kappa_max', 1.2).value)",
              "        self.kappa_max = float(p('kappa_max', 1.2).value)\n        self.gate_margin = float(p('gate_margin', 0.08).value)")
open(p, 'w').write(t)
print('patched')
