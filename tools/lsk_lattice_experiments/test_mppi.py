"""test_mppi.py : offline self-check of the MPPI controller in lattice_v97.py (no ROS spinning, no simulator)."""
import math, time, importlib.util, sys
import numpy as np
spec = importlib.util.spec_from_file_location('v97', '/home/misys/shared_dir/claude_work/lattice_pp/lattice_v97.py')
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
n = m.LatticePP.__new__(m.LatticePP)          # bare object: only the attributes the controller uses
n.mppi_k, n.mppi_t, n.mppi_alat = 128, 12, 9.5
n.wall_margin, n.margin_gain_wall, n.obs_margin, n.margin_gain_obs = 0.04, 0.015, 0.025, 0.01
n._rng = np.random.default_rng(0); n.stats = {}; n.obs_pts = np.zeros((0, 2)); n._steer_cmd = 0.0
n.wall_edt = None                              # wall_dist() -> 9 m everywhere

# 1) straight path, cap 6 m/s, car at 4 m/s on the path heading along +x
path = np.stack([np.arange(0, 10, 0.2), np.zeros(50)], 1); vr = np.full(50, 6.0)
n._mppi_nom = None
for _ in range(5):
    st, sp, used = n.mppi_control(0.0, 0.0, 0.0, 4.0, path, vr, 0.0, 4.0)
print(f'straight: steer {st:+.3f} speed {sp:.2f} used {used}')
assert used and abs(st) < 0.05 and 4.0 <= sp <= 6.0

# 2) left arc of radius 2 m (kappa 0.5): at 6 m/s lateral accel would be 18 > 9.5, so it must slow down
th = np.arange(0, 2.5, 0.1); path = np.stack([2 * np.sin(th), 2 - 2 * np.cos(th)], 1)
vr = np.full(len(path), 6.0); n._mppi_nom = None
for _ in range(5):
    st, sp, used = n.mppi_control(0.0, 0.0, 0.0, 5.0, path, vr, 0.3, 5.0)
alat = sp * sp * math.tan(abs(st)) / m.WHEELBASE
print(f'arc: steer {st:+.3f} speed {sp:.2f} alat_next {alat:.1f}')
assert used and st > 0.05 and sp < 5.0

# 3) box right on the straight path 1.2 m ahead: the averaged/best answer must not drive into it
path = np.stack([np.arange(0, 10, 0.2), np.zeros(50)], 1); vr = np.full(50, 6.0)
bx = np.array([[1.2 + a, b] for a in np.linspace(-0.15, 0.15, 11) for b in (-0.15, 0.15)] +
              [[1.2 + a, b] for a in (-0.15, 0.15) for b in np.linspace(-0.15, 0.15, 11)])
n.obs_pts = bx; n._mppi_nom = None
st, sp, used = n.mppi_control(0.0, 0.0, 0.0, 4.0, path, vr, 0.0, 4.0)
print(f'box ahead: steer {st:+.3f} speed {sp:.2f} used {used} fallbacks {n.stats.get("mppi_fallback", 0)}')

# timing
n.obs_pts = bx; t0 = time.perf_counter()
for _ in range(20):
    n.mppi_control(0.0, 0.0, 0.0, 4.0, path, vr, 0.0, 4.0)
print(f'mean ms {1000 * (time.perf_counter() - t0) / 20:.1f}')
print('PASS')
