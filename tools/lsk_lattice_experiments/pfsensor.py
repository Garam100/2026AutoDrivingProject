"""Offline check of the stack particle filter's sensor model (development only): same range_libc calls and
the same table as particle_filter.py, evaluated at the ground-truth laser pose and at perturbed poses."""
import sys, os, yaml, numpy as np
sys.path.insert(0, '/home/misys/forza_ws/race_stack/install/particle_filter/lib/python3.10/site-packages')
import range_libc
from PIL import Image
from nav_msgs.msg import OccupancyGrid

d = np.load(sys.argv[1]); my = yaml.safe_load(open(sys.argv[2]))
cfg = yaml.safe_load(open('/home/misys/forza_ws/race_stack/install/particle_filter/share/particle_filter/config/localize.yaml'))['particle_filter']['ros__parameters']
img = np.array(Image.open(os.path.join(os.path.dirname(sys.argv[2]), my['image'])).convert('L'), dtype=float) / 255.
occp = 1 - img if not my.get('negate', 0) else img
data = np.where(occp > my['occupied_thresh'], 100, np.where(occp < my['free_thresh'], 0, -1)).astype(np.int8)[::-1]
m = OccupancyGrid(); m.info.resolution = float(my['resolution']); m.info.width = data.shape[1]; m.info.height = data.shape[0]
m.info.origin.position.x = float(my['origin'][0]); m.info.origin.position.y = float(my['origin'][1]); m.info.origin.orientation.w = 1.0
m.data = data.flatten().tolist()
omap = range_libc.PyOMap(m)
res = m.info.resolution
MAXPX = int(cfg['max_range'] / res)
rm = range_libc.PyRayMarching(omap, MAXPX)
zs, zm, zr, zh, sh = cfg['z_short'], cfg['z_max'], cfg['z_rand'], cfg['z_hit'], cfg['sigma_hit']
W = MAXPX + 1
T = np.zeros((W, W))
for dd in range(W):
    r = np.arange(W, dtype=float); z = r - dd
    p = zh * np.exp(-z * z / (2 * sh * sh)) / (sh * np.sqrt(2 * np.pi))
    if dd > 0: p += np.where(r < dd, 2.0 * zs * (dd - r) / dd, 0)
    p += np.where(r.astype(int) == MAXPX, zm, 0); p += np.where(r < MAXPX, zr / MAXPX, 0)
    T[:, dd] = p / p.sum()
rm.set_sensor_model(T)
amin, amax, ainc, n = d['meta']
ang = (amin + ainc * np.arange(int(n)))[::cfg['angle_step']].astype(np.float32)
P = d['pose']; R = d['ranges']
k = int(sys.argv[3]) if len(sys.argv) > 3 else len(P) // 3
x, y, th, v = P[k]
lx, ly = x + 0.27 * np.cos(th), y + 0.27 * np.sin(th)
obs = np.array(R[k][::cfg['angle_step']], dtype=np.float32); obs[~np.isfinite(obs)] = cfg['max_range']
pert = [(0, 0, 0), (0.05, 0, 0), (0.1, 0, 0), (0.3, 0, 0), (1.0, 0, 0), (0, 0.1, 0), (0, 0.3, 0),
        (0, 0, 0.02), (0, 0, 0.05), (0, 0, 0.2), (0, 0, 0.5)]
q = np.array([[lx + a * np.cos(th) - b * np.sin(th), ly + a * np.sin(th) + b * np.cos(th), th + c] for a, b, c in pert], dtype=np.float32)
ranges = np.zeros(len(q) * len(ang), dtype=np.float32)
rm.calc_range_repeat_angles(q, ang, ranges)
w = np.zeros(len(q), dtype=np.float64)
rm.eval_sensor_model(obs, ranges, w, len(ang), len(q))
w2 = np.power(w, 1 / cfg['squash_factor'])
print('scan k', k, 'v', round(v, 2), 'beams', len(ang))
print('raycast at GT vs measured (first 10 beams):', np.round(ranges[:10], 2), np.round(obs[:10], 2))
print('median |raycast-obs| at GT', np.median(np.abs(ranges[:len(ang)] - obs)).round(3))
for (a, b, c), wi, wj in zip(pert, w, w2):
    print(f'dx {a:4.2f} dy {b:4.2f} dth {c:4.2f}  log weight {np.log(max(wi, 1e-300)):9.2f}  squashed rel {wj / w2[0]:.3e}')
