"""lossmap.py PREFIX [SCALE] : for the fastest trace lap in a benchmark set, time lost per 2 m of raceline s vs raceline vx*SCALE, with the binding limiter."""
import sys, glob, csv, json, numpy as np
from collections import Counter
w = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[q['x_m'], q['y_m']] for q in w]); S = np.array([q['s_m'] for q in w]); VX = np.array([q['vx_mps'] for q in w]); KR = np.abs(np.array([q['kappa_radpm'] for q in w]))
L = S[-1] + np.hypot(*(X[0] - X[-1])); scale = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
if len(sys.argv) > 3: VX = np.minimum(VX, np.sqrt(float(sys.argv[3]) / np.maximum(KR, 1e-3)) / scale)  # ideal capped at a_lat on raceline curvature
best = None
for f in glob.glob('/home/misys/shared_dir/claude_work/lattice_pp/results/' + sys.argv[1] + '_s*/debug/lattice_trace.csv'):
    R = list(csv.DictReader(open(f)))
    if len(R) < 10: continue
    P = np.array([[float(r['x']), float(r['y'])] for r in R]); T = np.array([float(r['t']) for r in R])
    i = np.argmin(((P[:, None, :] - X[None]) ** 2).sum(-1), 1); s = S[i]
    wraps = [k for k in range(1, len(s)) if s[k - 1] - s[k] > L / 2]
    for a, b in zip(wraps, wraps[1:]):
        if np.all(np.diff(s[a:b]) > -2.0) and (best is None or T[b] - T[a] < best[0]):
            best = (T[b] - T[a], f, R[a:b], s[a:b], T[a:b])
lt, f, R, s, T = best
print(f'fastest trace lap {lt:.2f} s in {f.split("/")[-3]}; ideal (vx*{scale}) {np.sum(np.diff(np.append(S, L)) / (VX * scale)):.2f} s')
edges = np.arange(0, L + 2, 2.0); rows = []
for lo in edges[:-1]:
    m = (s >= lo) & (s < lo + 2)
    if m.sum() < 2: continue
    idx = np.where(m)[0]; dt = T[idx[-1]] - T[idx[0]] + (T[min(idx[-1] + 1, len(T) - 1)] - T[idx[-1]])
    wm = (S >= lo) & (S < lo + 2); ideal = np.sum(np.diff(np.append(S, L))[wm] / (VX[wm] * scale))
    lims = Counter(R[k]['lim'] for k in idx).most_common(1)[0][0]
    v = np.mean([float(R[k]['v']) for k in idx]); cmd = np.mean([float(R[k]['cmd']) for k in idx])
    rows.append((dt - ideal, lo, dt, ideal, v, cmd, np.mean(VX[wm]) * scale, lims, np.mean([float(R[k]['tight']) for k in idx]), np.mean([float(R[k]['vis']) for k in idx]), np.mean([float(R[k]['kmax']) for k in idx]), X[wm].mean(0)))
print(f'total loss {sum(r[0] for r in rows):.2f} s')
for r in sorted(rows, reverse=True)[:14]:
    print(f's {r[1]:5.1f} xy ({r[11][0]:5.1f},{r[11][1]:6.1f}) loss {r[0]:+.2f} t {r[2]:.2f}/{r[3]:.2f} v {r[4]:.2f} cmd {r[5]:.2f} rl {r[6]:.2f} lim {r[7]:6s} tight {r[8]:.2f} vis {r[9]:.2f} kmax {r[10]:.2f}')
by = Counter()
for r in rows: by[r[7]] += r[0]
print('loss by limiter', {k: round(v, 2) for k, v in by.items()})
