"""p_devcurv.py SRC DST : the path-curvature speed limit applies only where the path leaves the raceline.
On the raceline its own speed profile already respects friction; the lattice path's curvature there is
mostly joint noise and was the largest single speed limit (36-43 % of driving time)."""
import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()


def rep(old, new):
    global t
    assert t.count(old) == 1, old[:70]
    t = t.replace(old, new)


rep("""        idx = self.frenet(path)[2]          # raceline index of every point of the path actually followed""",
    """        _, pdev, idx = self.frenet(path)    # raceline offset and index of every point of the path followed""")
rep("""        vlim = np.minimum(self.VX[idx[:-1]] * self.speed_scale, np.sqrt(self.a_lat / np.maximum(kap, 1e-3)))""",
    """        kap_v = np.where(np.abs(pdev[:-1]) > self.dev_curv, kap, 1e-3)
        vlim = np.minimum(self.VX[idx[:-1]] * self.speed_scale, np.sqrt(self.a_lat / np.maximum(kap_v, 1e-3)))""")
rep("""        v_cv = float(math.sqrt(self.a_lat / max(kap[min(j2, len(kap) - 1)], 1e-3))) if len(kap) else 99.0""",
    """        v_cv = float(math.sqrt(self.a_lat / max(kap_v[min(j2, len(kap_v) - 1)], 1e-3))) if len(kap_v) else 99.0""")
rep("""        self.start_delay = float(p('start_delay', 10.0).value)""",
    """        self.start_delay = float(p('start_delay', 10.0).value)
        self.dev_curv = float(p('dev_curv', 0.10).value)   # path-curvature limit only beyond this raceline offset""")
open(dst, 'w').write(t)
print('patched')
