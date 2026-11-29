"""limstat.py PREFIX : time share of the binding speed limit (trace column 'lim') over a benchmark set."""
import sys, glob, numpy as np, csv
from collections import defaultdict
tot = defaultdict(float); vsum = defaultdict(float)
for f in glob.glob('/home/misys/shared_dir/claude_work/lattice_pp/results/' + sys.argv[1] + '_s*/debug/lattice_trace.csv'):
    rows = list(csv.DictReader(open(f)))
    for a, b in zip(rows, rows[1:]):
        dt = min(max(float(b['t']) - float(a['t']), 0.0), 0.2)
        k = a.get('lim', '?') or '?'
        tot[k] += dt; vsum[k] += dt * float(a['v'])
s = sum(tot.values())
for k, v in sorted(tot.items(), key=lambda kv: -kv[1]):
    print(f'{k:10s} {v:7.1f} s {100 * v / s:5.1f} %  mean v {vsum[k] / max(v, 1e-9):.2f}')
