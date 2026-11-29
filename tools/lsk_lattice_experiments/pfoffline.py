"""Offline replay of the stack particle filter's MCL step on recorded scans (development only).
Odometry = ground-truth deltas (optionally delayed / noised). usage: pfoffline.py scaneval.npz map.yaml [key=val ...]"""
import sys, os, time, yaml, numpy as np
sys.path.insert(0, '/home/misys/forza_ws/race_stack/install/particle_filter/lib/python3.10/site-packages')
import range_libc
from PIL import Image
from nav_msgs.msg import OccupancyGrid

opt = dict(kv.split('=') for kv in sys.argv[3:])
f = lambda k, dflt: float(opt.get(k, dflt))
d = np.load(sys.argv[1]); my = yaml.safe_load(open(sys.argv[2]))
cfg = yaml.safe_load(open('/home/misys/forza_ws/race_stack/install/particle_filter/share/particle_filter/config/localize.yaml'))['particle_filter']['ros__parameters']
img = np.array(Image.open(os.path.join(os.path.dirname(sys.argv[2]), my['image'])).convert('L'), dtype=float) / 255.
occp = 1 - img if not my.get('negate', 0) else img
data = np.where(occp > my['occupied_thresh'], 100, np.where(occp < my['free_thresh'], 0, -1)).astype(np.int8)[::-1]
m = OccupancyGrid(); m.info.resolution = float(my['resolution']); m.info.width = data.shape[1]; m.info.height = data.shape[0]
m.info.origin.position.x = float(my['origin'][0]); m.info.origin.position.y = float(my['origin'][1]); m.info.origin.orientation.w = 1.0
m.data = data.flatten().tolist()
res = m.info.resolution; MAXPX = int(cfg['max_range'] / res)
rm = range_libc.PyRayMarching(range_libc.PyOMap(m), MAXPX)
zs, zm, zr, zh = cfg['z_short'], cfg['z_max'], cfg['z_rand'], cfg['z_hit']
sh = f('sigma', cfg['sigma_hit'])
W = MAXPX + 1; T = np.zeros((W, W))
for dd in range(W):
    r = np.arange(W, dtype=float); z = r - dd
    p = zh * np.exp(-z * z / (2 * sh * sh)) / (sh * np.sqrt(2 * np.pi))
    if dd > 0: p += np.where(r < dd, 2.0 * zs * (dd - r) / dd, 0)
    p += np.where(r.astype(int) == MAXPX, zm, 0); p += np.where(r < MAXPX, zr / MAXPX, 0)
    T[:, dd] = p / p.sum()
if opt.get('scale', '1') == '1':
    T /= np.median(np.diag(T)[1:-1])
rm.set_sensor_model(T)
N = int(f('n', cfg['max_particles'])); step = int(f('step', cfg['angle_step']))
dx_, dy_, dth_ = f('dx', cfg['motion_dispersion_x']), f('dy', cfg['motion_dispersion_y']), f('dth', cfg['motion_dispersion_theta'])
squash = f('squash', cfg['squash_factor']); every = int(f('every', 2)); off = f('off', 0.27)
amin, amax, ainc, nb = d['meta']
ang = (amin + ainc * np.arange(int(nb)))[::step].astype(np.float32)
P = d['pose']; R = d['ranges']; t = d['t']
rng = np.random.default_rng(0)
x, y, th = P[0, :3]
parts = np.c_[x + off * np.cos(th) + rng.normal(0, .1, N), y + off * np.sin(th) + rng.normal(0, .1, N), th + rng.normal(0, .05, N)]
w = np.ones(N) / N
ranges = np.zeros(N * len(ang), dtype=np.float32)
errs = []
last = P[0, :3]
lagn = int(round(f('lag', 0) / np.median(np.diff(t))))
OD = np.load(opt['odom'])[:, :4] if 'odom' in opt else None
last = P[0, :3] if OD is None else OD[max(np.searchsorted(OD[:, 0], t[0], side='right') - 1, 0), 1:4]
tcpu = 0.0
for k in range(1, len(P), every):
    tk = time.perf_counter()
    cur = P[max(k - lagn, 0), :3]  # odometry pose that is lag seconds old, paired with the newest scan
    if OD is not None:  # recorded EKF odometry: newest message stamped at or before this scan
        j = max(np.searchsorted(OD[:, 0], t[k], side='right') - 1, 0)
        cur = OD[j, 1:4]
    c, s = np.cos(-last[2]), np.sin(-last[2])
    ddx, ddy = cur[0] - last[0], cur[1] - last[1]
    lx, ly = c * ddx - s * ddy, s * ddx + c * ddy
    dth = np.arctan2(np.sin(cur[2] - last[2]), np.cos(cur[2] - last[2]))
    if opt.get('laserfix', '1') == '1':
        lx += off * (np.cos(dth) - 1); ly += off * np.sin(dth)
    last = cur
    idx = rng.choice(N, N, p=w); parts = parts[idx]
    cs, sn = np.cos(parts[:, 2]), np.sin(parts[:, 2])
    parts[:, 0] += cs * lx - sn * ly + rng.normal(0, dx_, N)
    parts[:, 1] += sn * lx + cs * ly + rng.normal(0, dy_, N)
    parts[:, 2] += dth + rng.normal(0, dth_, N)
    obs = np.array(R[k][::step], dtype=np.float32); obs[~np.isfinite(obs)] = cfg['max_range']
    q = parts.astype(np.float32)
    rm.calc_range_repeat_angles(q, ang, ranges)
    w = np.zeros(N)
    rm.eval_sensor_model(obs, ranges, w, len(ang), N)
    w = np.power(w, 1 / squash)
    sw = w.sum()
    if not np.isfinite(sw) or sw <= 0:
        w = np.ones(N) / N; errs.append((t[k], np.nan, np.nan, P[k, 3])); continue
    w /= sw
    est = w @ parts
    tcpu += time.perf_counter() - tk
    bx, by = est[0] - off * np.cos(est[2]), est[1] - off * np.sin(est[2])
    truth = P[k, :3]
    errs.append((t[k], np.hypot(bx - truth[0], by - truth[1]), abs(np.arctan2(np.sin(est[2] - truth[2]), np.cos(est[2] - truth[2]))), P[k, 3]))
e = np.array(errs); tt = e[:, 0] - e[0, 0]
print(opt, 'updates', len(e), 'resets', int(np.isnan(e[:, 1]).sum()), 'ms/update', round(1000 * tcpu / len(e), 1))
ok = ~np.isnan(e[:, 1])
print('err median', np.nanmedian(e[:, 1]).round(3), 'p90', np.nanpercentile(e[:, 1], 90).round(3), 'max', np.nanmax(e[:, 1]).round(2), 'yaw p90', np.nanpercentile(e[:, 2], 90).round(3))
for j in range(0, len(e), max(1, len(e) // 12)):
    print(f'  t {tt[j]:5.1f} v {e[j,3]:4.1f} err {e[j,1]:6.3f} yaw {e[j,2]:.3f}')
