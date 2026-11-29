"""p_cons.py : v99 -> v104 (whole-path consistency cost w_pc) and v105 (separate wall-clearance cost weight w_wall)."""
src = open('lattice_v99.py').read()
def rep(s, a, b):
    assert s.count(a) == 1, a
    return s.replace(a, b)
P_DECL = "        self.w_clear = float(p('w_clear', 0.6).value)\n"
COST = "                + self.w_clear / (np.minimum(WD.min(axis=1), 1.0) + 0.05) + 0.05 * curv + 0.3 / LT)\n"
# v104: penalise the mean lateral gap to the previous tick's chosen path over the shared s range
v104 = rep(src, P_DECL, P_DECL + "        self.w_pc = float(p('w_pc', 2.0).value)\n")
v104 = rep(v104, COST, COST + """        pp = getattr(self, 'prev_plan', None)
        if self.w_pc > 0.0 and pp is not None and time.monotonic() - pp[0] < 0.3:
            rel = (s0 + ss - pp[1]) % self.L
            sh = rel <= pp[2][-1]
            if sh.sum() >= 3:
                cost = cost + self.w_pc * np.abs(D[:, sh] - np.interp(rel[sh], pp[2], pp[3])[None, :]).mean(axis=1)
""")
v104 = rep(v104, "        self.prev_target = float(TG[k])\n", "        self.prev_target = float(TG[k])\n        self.prev_plan = (time.monotonic(), s0, ss, D[k].copy())\n")
open('lattice_v104.py', 'w').write(v104)
# v105: wall-clearance cost weight separate from the obstacle one (hard wall margin unchanged)
v105 = rep(src, P_DECL, P_DECL + "        self.w_wall = float(p('w_wall', 0.15).value)\n")
v105 = rep(v105, COST, COST.replace('self.w_clear / (np.minimum(WD', 'self.w_wall / (np.minimum(WD'))
open('lattice_v105.py', 'w').write(v105)
print('ok')
