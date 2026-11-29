import glob, sys, math, numpy as np
from scipy.spatial import cKDTree
OFFS = np.array([0.0, 0.1, 0.2, 0.3]); R = math.hypot(0.05, 0.155)
S = sorted([dict(np.load(f)) for f in glob.glob(sys.argv[1] + '/debug/lattice_ring_*.npz')], key=lambda d: float(d['t']))
for d in S[-8:]:
    p = d['path']; o = d['obs']
    hd = np.arctan2(np.gradient(p[:, 1]), np.gradient(p[:, 0]))
    c = np.stack([p[:, None, 0] + OFFS * np.cos(hd)[:, None], p[:, None, 1] + OFFS * np.sin(hd)[:, None]], -1).reshape(-1, 2)
    cl = (cKDTree(o).query(c)[0] - R).reshape(len(p), 4).min(1) if len(o) else np.full(len(p), 9.)
    j = int(np.argmin(cl))
    x, y, th = d['pose']
    print('t %+.2f pose (%.2f,%.2f,%.2f) v %.1f path0 (%.2f,%.2f) len %d  minclear %.3f at pt %d (%.2f,%.2f) nobs %d' % (float(d['t']) - float(S[-1]['t']), x, y, th, float(d['speed']), p[0, 0], p[0, 1], len(p), cl[j], j, p[j, 0], p[j, 1], len(o)))
