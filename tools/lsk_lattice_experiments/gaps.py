"""gaps.py PREFIX : control-loop stalls (trace gaps > 0.15 s) per run: count, worst, where and at what speed."""
import sys, glob, csv
from collections import Counter
for f in sorted(glob.glob('/home/misys/shared_dir/claude_work/lattice_pp/results/' + sys.argv[1] + '_s*/debug/lattice_trace.csv')):
    rows = list(csv.DictReader(open(f)))
    g = []
    for a, b in zip(rows, rows[1:]):
        dt = float(b['t']) - float(a['t'])
        if dt > 0.15:
            g.append((dt, float(a['v']), round(float(a['x'])), round(float(a['y'])), a.get('lim', '')))
    big = [x for x in g if x[0] > 0.4]
    print(f.split('/')[-3], 'gaps>0.15s', len(g), 'gaps>0.4s', len(big), 'worst %.2f' % max([x[0] for x in g] or [0]),
          'fast(v>3)&>0.4s', [(round(x[0], 2), round(x[1], 1), x[2], x[3], x[4]) for x in big if x[1] > 3][:6])
