import sys, numpy as np
a = np.load(sys.argv[1])
t, e, ey, v, px, py, gx, gy = a.T
t = t - t[0]
print('n', len(a), 'duration', round(t[-1], 1))
for k in np.linspace(0, len(a) - 1, 25).astype(int):
    print(f't {t[k]:6.1f} v {v[k]:4.1f} pf ({px[k]:7.2f},{py[k]:7.2f}) gt ({gx[k]:7.2f},{gy[k]:7.2f}) err {e[k]:6.2f} yaw {ey[k]:.2f}')
# best rigid transform gt -> pf (is it a constant frame offset?)
P = np.c_[gx, gy]; Q = np.c_[px, py]
mp, mq = P.mean(0), Q.mean(0)
U, S, Vt = np.linalg.svd((P - mp).T @ (Q - mq))
R = (U @ Vt).T
if np.linalg.det(R) < 0:
    Vt[1] *= -1; R = (U @ Vt).T
tr = mq - R @ mp
res = np.linalg.norm((R @ P.T).T + tr - Q, axis=1)
print('rigid fit rot deg', np.degrees(np.arctan2(R[1, 0], R[0, 0])).round(2), 'trans', tr.round(2),
      'residual median', np.median(res).round(3), 'p90', np.percentile(res, 90).round(3))
print('gt range x', gx.min().round(1), gx.max().round(1), 'y', gy.min().round(1), gy.max().round(1))
print('pf range x', px.min().round(1), px.max().round(1), 'y', py.min().round(1), py.max().round(1))
