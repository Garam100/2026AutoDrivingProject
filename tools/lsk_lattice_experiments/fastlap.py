"""fastlap.py RUN [LAP_SECONDS_MAX] : for the fastest laps of a run, where time is lost against the raceline
profile (VX * 0.9) per 4 m of track, and which limit set the speed there. Offline analysis of trace.csv."""
import sys, csv, json, math
import numpy as np
run = sys.argv[1]
R = '/home/misys/shared_dir/claude_work/lattice_pp/results/' + run
w = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[p['x_m'], p['y_m']] for p in w]); S = np.array([p['s_m'] for p in w]); VX = np.array([p['vx_mps'] for p in w])
L = S[-1]
rows = list(csv.DictReader(open(R + '/debug/lattice_trace.csv')))
t = np.array([float(r['t']) for r in rows]); xy = np.array([[float(r['x']), float(r['y'])] for r in rows])
v = np.array([float(r['v']) for r in rows]); lim = [r['lim'] for r in rows]
i = np.argmin(((X[None, :, :] - xy[:, None, :]) ** 2).sum(-1), axis=1)
s = S[i]
# split into laps at the wrap of s (large backward jump)
cuts = [0] + [k for k in range(1, len(s)) if s[k - 1] - s[k] > L / 2] + [len(s)]
laps = [(cuts[a], cuts[a + 1]) for a in range(len(cuts) - 1) if t[cuts[a + 1] - 1] - t[cuts[a]] > 6]
full = [(a, b, t[b - 1] - t[a]) for a, b in laps if s[a] < 2 and s[b - 1] > L - 2]
full.sort(key=lambda z: z[2])
ideal = np.sum(np.diff(S) / np.maximum(0.9 * VX[:-1], 0.1))
print(f'raceline lap at 0.9*VX: {ideal:.2f} s; full laps found {len(full)}')
for a, b, T in full[:2]:
    print(f'== lap {T:.2f} s (samples {a}-{b})')
    seg = np.floor(s[a:b] / 4).astype(int)
    dt = np.diff(t[a:b], append=t[b - 1])
    for k in sorted(set(seg)):
        m = seg == k
        lo, hi = k * 4, k * 4 + 4
        sel = (S >= lo) & (S < hi)
        tid = np.sum(np.diff(S)[sel[:-1]] / np.maximum(0.9 * VX[:-1][sel[:-1]], 0.1))
        ls = {}
        for q in np.flatnonzero(m):
            ls[lim[a + q]] = ls.get(lim[a + q], 0) + dt[q]
        top = sorted(ls.items(), key=lambda z: -z[1])[:2]
        print(f's {lo:4.0f}-{hi:<3.0f} t {dt[m].sum():5.2f} ideal {tid:5.2f} loss {dt[m].sum() - tid:+5.2f}  '
              f'v mean {v[a:b][m].mean():4.1f} vx0.9 {0.9 * VX[sel].mean():4.1f}  ' + ' '.join(f'{n}:{d:.2f}' for n, d in top))
