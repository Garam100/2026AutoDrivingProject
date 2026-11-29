"""kapcmp.py RUN : on rows where the curvature limit binds, path kmax (first 2 m) vs raceline |kappa| over the
same 2 m, and the commanded speed vs scale*VX."""
import sys, csv, json, numpy as np
w = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[q['x_m'], q['y_m']] for q in w]); K = np.abs(np.array([q['kappa_radpm'] for q in w])); VX = np.array([q['vx_mps'] for q in w])
rows = [r for r in csv.DictReader(open('results/' + sys.argv[1] + '/debug/lattice_trace.csv')) if r['lim'] == 'curv']
xy = np.array([[float(r['x']), float(r['y'])] for r in rows])
i = np.argmin(((X[None] - xy[:, None]) ** 2).sum(-1), axis=1)
kr = np.array([K[(np.arange(j, j + 10)) % len(K)].max() for j in i])
kp = np.array([float(r['kmax']) for r in rows]); cmd = np.array([float(r['cmd']) for r in rows])
print('rows', len(rows), 'path kmax / raceline kmax: median %.2f p25 %.2f p75 %.2f' % tuple(np.percentile(kp / np.maximum(kr, 0.05), [50, 25, 75])))
print('cmd / (0.95 VX): median %.2f' % np.median(cmd / (0.95 * VX[i])))
for lo, hi in ((0, .2), (.2, .5), (.5, 1), (1, 2)):
    m = (kr >= lo) & (kr < hi)
    if m.any(): print(f'raceline k {lo}-{hi}: n {m.sum()} path k median {np.median(kp[m]):.2f} raceline k median {np.median(kr[m]):.2f}')
