"""kapcheck2.py : the arc-length curvature formula of v99 against the exact offset curvature (no ROS)."""
import json
import numpy as np
w = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[q['x_m'], q['y_m']] for q in w]); S = np.array([q['s_m'] for q in w]); K = np.array([q['kappa_radpm'] for q in w])
P = np.array([q['psi_rad'] for q in w]); N = np.stack([-np.sin(P), np.cos(P)], 1)
ss = np.arange(17.0, 25.0, 0.2)
bx = np.interp(ss, S, X[:, 0]); by = np.interp(ss, S, X[:, 1])
nx = np.interp(ss, S, N[:, 0]); ny = np.interp(ss, S, N[:, 1])
kr = np.interp(ss, S, K)
worst = 0.0
for d in (-0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3):
    x, y = bx + nx * d, by + ny * d
    hd = np.unwrap(np.arctan2(np.gradient(y), np.gradient(x)))
    kap = np.abs(np.gradient(hd)) / np.hypot(np.gradient(x), np.gradient(y))
    exact = np.abs(kr / (1 - kr * d))
    err = np.abs(kap[2:-2] - exact[2:-2]).max()
    worst = max(worst, err)
    print(f'd {d:+.1f}: arc-length kap max {kap[2:-2].max():.3f} exact max {exact[2:-2].max():.3f} max abs err {err:.3f}')
assert worst < 0.1, worst
print('PASS')
