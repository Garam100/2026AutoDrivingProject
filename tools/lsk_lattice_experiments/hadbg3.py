import numpy as np, json
from scipy.spatial import cKDTree
X = np.array([[w['x_m'], w['y_m'], w['s_m'], w['psi_rad']] for w in json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']])
wtree = cKDTree(X[:, :2]); s_of = lambda xy: X[wtree.query(xy)[1], 2]
print(s_of(np.array([[-1.05, -6.93]])), s_of(np.array([[-1.05, -6.93], [-0.8, -5.0]])))
print(X[:3], X[-3:], len(X))
d = np.load('/tmp/ha_dbg.npz'); print('ext', d['ext'], 'center SP', d['SP'][90, 90], d['SP'][88:92, 88:92])
half, cell, x, y = 4.5, 0.05, -1.049, -6.929
n = int(2 * half / cell); gx0, gy0 = x - half, y - half
cx = gx0 + (np.arange(n) + 0.5) * cell
GX, GY = np.meshgrid(cx, cx)
S = s_of(np.stack([GX.ravel(), GY.ravel()], 1)).reshape(n, n)
print('direct center s', S[90, 90], GX[90, 90], GY[90, 90])
