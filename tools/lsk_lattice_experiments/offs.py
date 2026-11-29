"""offs.py RUN : signed lateral offset of the car from the raceline over s (per 2 m), first full lap pass after 20 s."""
import sys, csv, json, numpy as np
w = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[q['x_m'], q['y_m']] for q in w]); S = np.array([q['s_m'] for q in w]); P = np.array([q['psi_rad'] for q in w]); K = np.array([q['kappa_radpm'] for q in w])
R = list(csv.DictReader(open('/home/misys/shared_dir/claude_work/lattice_pp/results/' + sys.argv[1] + '/debug/lattice_trace.csv')))
Q = np.array([[float(r['x']), float(r['y'])] for r in R])
i = np.argmin(((Q[:, None] - X[None]) ** 2).sum(-1), 1)
d = (Q[:, 0] - X[i, 0]) * -np.sin(P[i]) + (Q[:, 1] - X[i, 1]) * np.cos(P[i])
for lo in range(0, 50, 2):
    m = (S[i] >= lo) & (S[i] < lo + 2)
    if m.any(): print(f's {lo:2d} k_rl {np.abs(K[(S>=lo)&(S<lo+2)]).mean():.2f} d mean {d[m].mean():+.2f} p90|d| {np.percentile(np.abs(d[m]),90):.2f} kmax_trace {np.mean([float(R[k]["kmax"]) for k in np.where(m)[0]]):.2f}')
yaw = np.unwrap(np.array([float(r['yaw']) for r in R])); ds = np.hypot(*np.diff(Q, axis=0).T)
kdrv = np.abs(np.diff(yaw)) / np.maximum(ds, 1e-3); kst = np.abs(np.tan([float(r['steer']) for r in R])) / 0.3302
print('--- driven vs commanded vs planned curvature (moving rows only)')
for lo in range(0, 50, 2):
    m = (S[i[:-1]] >= lo) & (S[i[:-1]] < lo + 2) & (ds > 0.05)
    if m.any(): print(f's {lo:2d} k_rl {np.abs(K[(S>=lo)&(S<lo+2)]).mean():.2f} k_driven {np.median(kdrv[m]):.2f} k_steer {np.median(kst[:-1][m]):.2f} k_plan {np.median([float(R[k]["kmax"]) for k in np.where(m)[0]]):.2f}')
