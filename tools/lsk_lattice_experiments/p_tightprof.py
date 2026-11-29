"""p_tightprof.py : v104 -> v111. The tight-gap limit (v_tight0 + gain * clearance over the next 2 m) was applied only
at the car, so a narrow spot found 2 m ahead at 8.7 m/s asked for ~11 m/s^2 and spun the car at the lap line.
v111 applies the same limit at every point of the planned path before the backward braking pass, so the car
brakes for it at a_brake from further away. The scalar limit at the car is kept unchanged."""
src = open('lattice_v104.py').read()
def rep(s, a, b):
    assert s.count(a) == 1, a
    return s.replace(a, b)
P = "        self.w_clear = float(p('w_clear', 0.6).value)\n"
s = rep(src, P, P + "        self.tight_profile = bool(p('tight_profile', True).value)\n")
A = "        self.tight_k = float(self.tight[k])\n"
s = rep(s, A, A + "        self.clr_prof = (np.minimum(C[k], WD[k]).copy(), found)\n")
B = "        # backward braking pass\n"
s = rep(s, B, """        cp = getattr(self, 'clr_prof', None)
        if self.tight_profile and cp is not None and cp[1] and len(cp[0]) == len(vlim) and getattr(self, 'ha_path', None) is None:
            c = cp[0]
            tmin = np.array([c[j:j + 10].min() for j in range(len(c))])   # clearance over the next 2 m of each point
            vlim = np.minimum(vlim, self.v_tight0 + self.v_tight_gain * np.maximum(0.0, tmin))
""" + B)
open('lattice_v111.py', 'w').write(s)
print('ok')
