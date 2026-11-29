"""p_kapsmooth.py SRC DST : curvature speed limit on the path curvature averaged over the pure-pursuit
lookahead. Pure pursuit steers on the chord to a point Ld ahead, so the curvature the car drives is the
path curvature averaged over ~Ld; on curv-limited ticks the raw (0.2 m) path curvature was 1.4x the raceline
curvature (start-of-path correction wiggles) and capped speed at ~0.85 of the profile. Planning checks unchanged."""
import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()
def rep(old, new):
    global t
    assert t.count(old) == 1, old[:70]
    t = t.replace(old, new)
rep("""        self.a_lat = float(p('a_lat', 9.0).value)""",
    """        self.a_lat = float(p('a_lat', 9.0).value)
        self.kap_smooth = bool(p('kap_smooth', True).value)""")
rep("""        vlim = np.minimum(self.VX[idx[:-1]] * self.speed_scale, np.sqrt(self.a_lat / np.maximum(kap, 1e-3)))""",
    """        kap_v = kap
        if self.kap_smooth and len(kap) > 3:
            nw = max(1, min(len(kap), int(round(min(2.4, self.la_min + self.la_gain * v) / 0.2))))
            if nw > 1:
                kap_v = np.convolve(np.pad(kap, (nw // 2, nw - 1 - nw // 2), mode='edge'), np.ones(nw) / nw, mode='valid')
        vlim = np.minimum(self.VX[idx[:-1]] * self.speed_scale, np.sqrt(self.a_lat / np.maximum(kap_v, 1e-3)))""")
rep("""        v_cv = float(math.sqrt(self.a_lat / max(kap[min(j2, len(kap) - 1)], 1e-3))) if len(kap) else 99.0""",
    """        v_cv = float(math.sqrt(self.a_lat / max(kap_v[min(j2, len(kap_v) - 1)], 1e-3))) if len(kap_v) else 99.0""")
open(dst, 'w').write(t)
print('patched')
