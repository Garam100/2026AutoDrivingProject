"""slowspots.py RUN... : where (grid 1 m) and under which limit the car spends time below 1.5 m/s."""
import sys, csv
from collections import defaultdict
tot = defaultdict(float)
lim = defaultdict(lambda: defaultdict(float))
for run in sys.argv[1:]:
    f = '/home/misys/shared_dir/claude_work/lattice_pp/results/%s/debug/lattice_trace.csv' % run
    rows = list(csv.DictReader(open(f)))
    for a, b in zip(rows, rows[1:]):
        dt = min(max(float(b['t']) - float(a['t']), 0.0), 0.2)
        if float(a['v']) < 1.5:
            k = (round(float(a['x'])), round(float(a['y'])))
            tot[k] += dt
            lim[k][a.get('lim', '?')] += dt
s = sum(tot.values())
print('slow time total %.1f s' % s)
for k, v in sorted(tot.items(), key=lambda kv: -kv[1])[:15]:
    top = sorted(lim[k].items(), key=lambda kv: -kv[1])[:3]
    print(k, '%.1f s' % v, ' '.join('%s:%.1f' % t for t in top))
