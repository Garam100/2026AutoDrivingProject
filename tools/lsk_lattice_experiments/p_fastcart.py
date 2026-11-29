"""p_fastcart.py SRC DST : all lattice candidates share the same s samples, so interpolate the raceline frame
once per s sample instead of once per candidate point (same arithmetic per point -> identical result)."""
import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()


def rep(old, new):
    global t
    assert t.count(old) == 1, old[:70]
    t = t.replace(old, new)


rep("""    def cart(self, s, d):
        s = np.asarray(s) % self.L
        i0 = np.floor(s / self.ds_wp).astype(int) % len(self.S); i1 = (i0 + 1) % len(self.S)
        f = (s - i0 * self.ds_wp) / self.ds_wp
        base = self.X[i0] * (1 - f)[:, None] + self.X[i1] * f[:, None]
        n = self.N[i0] * (1 - f)[:, None] + self.N[i1] * f[:, None]
        return base + n * np.asarray(d)[:, None]""",
    """    def _frame(self, s):
        \"\"\"Raceline point and unit normal at arc length s (linear interpolation between waypoints).\"\"\"
        s = np.asarray(s) % self.L
        i0 = np.floor(s / self.ds_wp).astype(int) % len(self.S); i1 = (i0 + 1) % len(self.S)
        f = (s - i0 * self.ds_wp) / self.ds_wp
        base = self.X[i0] * (1 - f)[:, None] + self.X[i1] * f[:, None]
        n = self.N[i0] * (1 - f)[:, None] + self.N[i1] * f[:, None]
        return base, n

    def cart(self, s, d):
        base, n = self._frame(s)
        return base + n * np.asarray(d)[:, None]""")
rep("""        xy_all = self.cart(np.tile(s0 + ss, len(D)), D.ravel()).reshape(len(D), n, 2)""",
    """        base, nrm = self._frame(s0 + ss)     # every candidate uses the same s samples
        xy_all = base[None, :, :] + nrm[None, :, :] * D[:, :, None]""")
open(dst, 'w').write(t)
print('patched')
