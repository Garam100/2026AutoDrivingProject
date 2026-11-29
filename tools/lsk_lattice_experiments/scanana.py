"""Compare recorded scans with ray casts of the map from the ground-truth pose (development only).
usage: scanana.py scaneval.npz map.yaml"""
import sys, yaml, os, numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

d = np.load(sys.argv[1]); my = yaml.safe_load(open(sys.argv[2]))
img = np.array(Image.open(os.path.join(os.path.dirname(sys.argv[2]), my['image'])).convert('L'), dtype=float) / 255.
res = my['resolution']; ox, oy = my['origin'][:2]
occ = (1 - img if not my.get('negate', 0) else img) > my.get('occupied_thresh', 0.65)
occ = occ[::-1]  # row 0 = lowest y
edt = distance_transform_edt(~occ) * res
H, W = occ.shape
amin, amax, ainc, n = d['meta']
ang = amin + ainc * np.arange(int(n))
sub = np.arange(0, int(n), 6)


def cast(x, y, th, angles, maxr=30.):
    a = th + angles
    r = np.zeros_like(a); done = np.zeros(a.shape, bool)
    for _ in range(400):
        px = x + r * np.cos(a); py = y + r * np.sin(a)
        ix = ((px - ox) / res).astype(int); iy = ((py - oy) / res).astype(int)
        ok = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
        dist = np.where(ok, edt[np.clip(iy, 0, H - 1), np.clip(ix, 0, W - 1)], 0.)
        hit = (dist < res * 0.5) | ~ok | (r > maxr)
        done |= hit
        r = np.where(done, r, r + np.maximum(dist, res * 0.5))
        if done.all(): break
    return r


def resid(pose, rng, off=0.27, flip=False, dth=0.):
    x, y, th, v = pose
    lx, ly = x + off * np.cos(th), y + off * np.sin(th)
    angs = ang[sub][::-1] if flip else ang[sub]
    c = cast(lx, ly, th + dth, angs)
    m = rng[sub]
    ok = np.isfinite(m) & (m < 20) & (c < 20)
    e = np.abs(m[ok] - c[ok])
    return np.median(e), np.mean(e < 0.1)


P = d['pose']; R = d['ranges']; t = d['t'] - d['t'][0]
print('scans', len(P), 'beams', int(n), 'fov', round(amax - amin, 3), 'speed max', P[:, 3].max().round(2))
idx = np.linspace(0, len(P) - 1, 14).astype(int)
for k in idx:
    a = resid(P[k], R[k]); b = resid(P[k], R[k], off=0.0); c = resid(P[k], R[k], flip=True)
    print(f't {t[k]:5.1f} v {P[k,3]:4.1f} | off .27 med {a[0]:.3f} in10cm {a[1]:.2f} | off 0 med {b[0]:.3f} | flipped med {c[0]:.3f}')
# timing: does a pose from a slightly different time fit better? (scan stamp vs data age)
print('time-shift test (median residual over moving scans):')
mv = [k for k in range(0, len(P), 7) if P[k, 3] > 3][:25]
for sh in [-6, -4, -2, 0, 2, 4]:
    es = []
    for k in mv:
        j = min(max(k + sh, 0), len(P) - 1)
        es.append(resid(P[j], R[k])[0])
    print(f'  shift {sh:+d} scans ({sh * np.median(np.diff(d["t"])) * 1000:+.0f} ms): {np.median(es):.3f}')
# noise level: residual distribution at standstill
st = [k for k in range(len(P)) if P[k, 3] < 0.05][:20]
if st:
    print('standstill residual median', np.median([resid(P[k], R[k])[0] for k in st]).round(3))
