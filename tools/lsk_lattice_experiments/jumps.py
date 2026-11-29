"""Pose jumps in lattice traces: displacement between ticks inconsistent with speed or heading (development)."""
import sys, glob, json, numpy as np
w = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[q['x_m'], q['y_m']] for q in w]); S = np.array([q['s_m'] for q in w])
allj = []
for pat in sys.argv[1:]:
    for f in glob.glob('/home/misys/shared_dir/claude_work/lattice_pp/results/' + pat + '/debug/lattice_trace.csv'):
        a = np.genfromtxt(f, delimiter=',', names=True)
        dt = np.diff(a['t']); dx = np.diff(a['x']); dy = np.diff(a['y'])
        d = np.hypot(dx, dy); vv = 0.5 * (a['v'][1:] + a['v'][:-1])
        lat = np.abs(-np.sin(a['yaw'][:-1]) * dx + np.cos(a['yaw'][:-1]) * dy)   # sideways motion
        back = (np.cos(a['yaw'][:-1]) * dx + np.sin(a['yaw'][:-1]) * dy) < -0.05
        ok = (dt > 0) & (dt < 0.2)
        jump = ok & ((np.abs(d - vv * dt) > 0.15) | (lat > 0.12) | back)
        for k in np.flatnonzero(jump):
            j = np.argmin(np.hypot(*(X - [a['x'][k], a['y'][k]]).T))
            allj.append((S[j], a['x'][k], a['y'][k], vv[k], d[k] - vv[k] * dt[k], lat[k]))
        print(f'{f.split("/")[-3]}: ticks {len(a)} jumps {jump.sum()}')
if allj:
    J = np.array(allj)
    h, e = np.histogram(J[:, 0], bins=np.arange(0, 50, 2))
    print('jumps by raceline s (2 m bins):', [(int(e[i]), int(h[i])) for i in np.argsort(-h)[:8]])
    print('speed at jumps: median %.1f' % np.median(J[:, 3]))
