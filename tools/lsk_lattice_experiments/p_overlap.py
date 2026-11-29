p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = "        floor = np.minimum(obs_margin, C[:, :1] - 0.005)"
assert old in t
t = t.replace(old, "        floor = np.maximum(0.0, np.minimum(obs_margin, C[:, :1] - 0.005))   # never overlap a box")
old = '''        speed = min(speed, self.v_tight0 + self.v_tight_gain * max(0.0, self.tight_k))'''
new = '''        speed = min(speed, self.v_tight0 + self.v_tight_gain * max(0.0, self.tight_k))
        if self.tight_k < 0.0 and getattr(self, 'ha_path', None) is None:
            speed = 0.0          # the plan would touch something within 2 m: do not drive into it'''
assert old in t; t = t.replace(old, new)
t = t.replace("    def footprint_free(self, x, y, th, otree, margin=0.01):", "    def footprint_free(self, x, y, th, otree, margin=0.03):")
open(p, 'w').write(t)
print('patched')
