"""p_arckap.py SRC DST : path curvature = heading change per metre of THE PATH, not per 0.2 m of raceline.
An offset path is shorter on the inside of a bend (by 1 - kappa d), so dividing by the raceline step
under-estimated inner curvature (hairpin, d +0.3: 1.01 computed, 1.53 real > 1.35 steering limit) and
over-estimated outer curvature. Both the kinematic check and the curvature speed limit used it."""
import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()


def rep(old, new):
    global t
    assert t.count(old) == 1, old[:70]
    t = t.replace(old, new)


rep("""        kap_all = np.abs(np.gradient(np.unwrap(hd_all, axis=1), axis=1)) / max(ss[1] - ss[0], 1e-3)""",
    """        step_all = np.hypot(np.gradient(xy_all[:, :, 0], axis=1), np.gradient(xy_all[:, :, 1], axis=1))
        kap_all = np.abs(np.gradient(np.unwrap(hd_all, axis=1), axis=1)) / np.maximum(step_all, 1e-3)""")
rep("""        kap = np.abs(np.gradient(hd) / 0.2)""",
    """        kap = np.abs(np.gradient(hd)) / np.maximum(np.hypot(dxy[:, 0], dxy[:, 1]), 1e-3)""")
open(dst, 'w').write(t)
print('patched')
