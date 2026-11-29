import sys, glob, os, numpy as np
d = sys.argv[1]
def load(n):
    p = os.path.join(d, 'odomeval_' + n + '.npy')
    return np.load(p) if os.path.exists(p) else None
gt = load('car_state_odom_GT')
for f in sorted(glob.glob(os.path.join(d, 'odomeval_*.npy'))):
    a = np.load(f); print(os.path.basename(f), a.shape, 'rate', round(len(a) / max(a[-1, 0] - a[0, 0], 1e-3), 1))
def wrap(x): return np.arctan2(np.sin(x), np.cos(x))
def gt_at(t, col):
    return np.interp(t, gt[:, 0], gt[:, col])
gyaw_u = np.unwrap(gt[:, 3])
for name in ['early_fusion_odom', 'odom', 'ego_racecar_odom']:
    o = load(name)
    if o is None: continue
    t0 = max(o[0, 0], gt[0, 0]); t1 = min(o[-1, 0], gt[-1, 0])
    ts = np.arange(t0 + 0.5, t1, 0.5)
    oy = np.interp(ts, o[:, 0], np.unwrap(o[:, 3])); gy = np.interp(ts, gt[:, 0], gyaw_u)
    dyo = np.diff(oy); dyg = np.diff(gy)
    ox = np.interp(ts, o[:, 0], o[:, 1]); oyy = np.interp(ts, o[:, 0], o[:, 2])
    gx = np.interp(ts, gt[:, 0], gt[:, 1]); gyy = np.interp(ts, gt[:, 0], gt[:, 2])
    dso = np.hypot(np.diff(ox), np.diff(oyy)); dsg = np.hypot(np.diff(gx), np.diff(gyy))
    print(f'== {name}: per 0.5 s window, heading-change error median {np.median(np.abs(dyo - dyg)):.3f} p90 {np.percentile(np.abs(dyo - dyg), 90):.3f} max {np.abs(dyo - dyg).max():.3f} rad')
    print(f'   distance error median {np.median(np.abs(dso - dsg)):.3f} p90 {np.percentile(np.abs(dso - dsg), 90):.3f} m ; vx speed median odom {np.median(o[:, 4]):.2f}')
    print('   cumulative heading drift (odom - gt) every 2 s:', np.round(((oy - oy[0]) - (gy - gy[0]))[::4], 2)[:30])
    print('   gt heading change every 2 s:', np.round(np.diff(gy[::4]), 2)[:30])
imu = load('imu')
if imu is not None:
    ts = imu[:, 0]; wz = imu[:, 1]
    gwz = np.gradient(gyaw_u, gt[:, 0]); g = np.interp(ts, gt[:, 0], gwz)
    print(f'== imu yaw rate vs gt yaw rate: bias {np.mean(wz - g):.3f} std {np.std(wz - g):.3f} rad/s; ratio fit {np.polyfit(g, wz, 1).round(3)}')
