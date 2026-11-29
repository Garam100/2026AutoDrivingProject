"""lapcells.py RUN : split the trace into laps and show where slow laps lose time (2 m cells)."""
import sys, csv, math
from collections import defaultdict
f = '/home/misys/shared_dir/claude_work/lattice_pp/results/%s/debug/lattice_trace.csv' % sys.argv[1]
rows = list(csv.DictReader(open(f)))
x0, y0 = float(rows[0]['x']), float(rows[0]['y'])
laps, cur, tl = [], defaultdict(float), float(rows[0]['t'])
lims = []
curlim = defaultdict(float)
for a, b in zip(rows, rows[1:]):
    dt = min(max(float(b['t']) - float(a['t']), 0.0), 0.2)
    x, y = float(a['x']), float(a['y'])
    k = (2 * round(x / 2), 2 * round(y / 2))
    cur[k] += dt
    curlim[a.get('lim', '?')] += dt
    if math.hypot(x - x0, y - y0) < 0.6 and float(a['t']) - tl > 6:
        laps.append((float(a['t']) - tl, cur)); lims.append(curlim)
        cur, tl, curlim = defaultdict(float), float(a['t']), defaultdict(float)
print('laps', [round(l[0], 1) for l in laps])
best = min(range(len(laps)), key=lambda i: laps[i][0])
cells = set().union(*[l[1].keys() for l in laps])
loss = {c: sum(l[1].get(c, 0) - laps[best][1].get(c, 0) for l in laps) for c in cells}
for c, v in sorted(loss.items(), key=lambda kv: -kv[1])[:10]:
    print(c, 'total loss vs best %.1f s' % v, ' per lap', [round(l[1].get(c, 0), 1) for l in laps])
for i, l in enumerate(lims):
    print(round(laps[i][0], 1), ' '.join('%s:%.1f' % t for t in sorted(l.items(), key=lambda kv: -kv[1])[:5]))
