import math, importlib.util
import numpy as np
spec = importlib.util.spec_from_file_location('v97', '/home/misys/shared_dir/claude_work/lattice_pp/lattice_v97.py')
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
n = m.LatticePP.__new__(m.LatticePP)
n.mppi_k, n.mppi_t, n.mppi_alat = 128, 12, 9.5
n.wall_margin, n.margin_gain_wall, n.obs_margin, n.margin_gain_obs = 0.04, 0.015, 0.025, 0.01
n._rng = np.random.default_rng(0); n.stats = {}; n.obs_pts = np.zeros((0, 2)); n._steer_cmd = 0.0; n.wall_edt = None
th = np.arange(0, 2.5, 0.1); path = np.stack([2 * np.sin(th), 2 - 2 * np.cos(th)], 1); vr = np.full(len(path), 6.0)
for name, s, v in (('straight', 0.0, 5.0), ('pp', 0.3, 5.0), ('turn slow', 0.17, 3.0), ('turn slow2', 0.2, 2.5)):
    U = np.tile([s, v], (1, 12, 1)).astype(float)
    X, Y, P, V, D = n.mppi_rollout(0.0, 0.0, 0.0, 5.0, U)
    c, cm = n.mppi_cost(U, X, Y, P, V, D, path, vr, None, 5.0)
    print(f'{name:10s} cost {c[0]:8.1f} clr {cm[0]:.2f} end ({X[0,-1]:.2f},{Y[0,-1]:.2f}) v_end {V[0,-1]:.2f}')
print('path len', len(path), 'path end', path[-1])
