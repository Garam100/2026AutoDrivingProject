p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
# S-shapes off (kept as a parameter)
t = t.replace("p('second_targets', [0.0, -0.3, 0.3])", "p('second_targets', [0.0])")
# escape mode: after being stuck, plan with contact-only margins and full steering
old = '''        wall_margin = self.wall_margin + self.margin_gain_wall * v
        obs_margin = self.obs_margin + self.margin_gain_obs * v'''
new = '''        wall_margin = self.wall_margin + self.margin_gain_wall * v
        obs_margin = self.obs_margin + self.margin_gain_obs * v
        kappa_max = self.kappa_max
        if self.escape:
            # stuck at (nearly) zero speed: the simulator's collision test reduces to contact,
            # so only require no contact, allow full steering lock and creep out slowly
            wall_margin, obs_margin, kappa_max = 0.005, 0.005, 1.35'''
assert old in t; t = t.replace(old, new)
t = t.replace("        kin_ok = kap_all[:, 1:].max(axis=1) <= self.kappa_max",
              "        kin_ok = kap_all[:, 1:].max(axis=1) <= kappa_max")
# track how long we have been stuck
old = '''        path, ss, idx, dk, clear, found = self.plan(x, y, yaw, v)'''
new = '''        stuck_for = now - getattr(self, '_last_found', now)
        self.escape = (v < 0.3 and stuck_for > 0.5)
        path, ss, idx, dk, clear, found = self.plan(x, y, yaw, v)
        if found:
            self._last_found = now'''
assert old in t; t = t.replace(old, new)
# in escape mode, a found path is driven slowly
old = '''        # tight gap ahead (obstacle or wall within a few cm): drive through slowly and precisely'''
new = '''        if self.escape and found:
            speed = min(speed, 0.4)
        # tight gap ahead (obstacle or wall within a few cm): drive through slowly and precisely'''
assert old in t; t = t.replace(old, new)
t = t.replace("        self.second_targets = [float(x) for x in p('second_targets', [0.0]).value]",
              "        self.second_targets = [float(x) for x in p('second_targets', [0.0]).value]\n        self.escape = False")
open(p, 'w').write(t)
print('patched')
