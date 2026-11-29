import numpy as np, json
d = np.load('/tmp/ha_dbg.npz'); gx0, gy0, cell = d['ext']
X = np.array([[w['x_m'], w['y_m'], w['s_m']] for w in json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']])
for (x, y) in [(-1.05, -6.93), (-0.8, -5.0), (0.0, -10.0), (-3, -4)]:
    r, c = int((y - gy0) / cell), int((x - gx0) / cell)
    i = np.argmin(np.hypot(X[:, 0] - x, X[:, 1] - y))
    print((x, y), 'SP', d['SP'][r, c], 'GEO', d['GEO'][r, c], 'nearest s', X[i, 2], X[i, :2])
