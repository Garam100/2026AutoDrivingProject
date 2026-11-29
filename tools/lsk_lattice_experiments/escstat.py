"""escstat.py PREFIX... : escape/no-path/HA episodes (v < 1 m/s stretches around them): how long, where,
what came before, and how the episode ended. Offline, reads trace.csv only."""
import sys, glob, csv
from collections import Counter
eps = []
for pre in sys.argv[1:]:
    for f in sorted(glob.glob('/home/misys/shared_dir/claude_work/lattice_pp/results/' + pre + '_s*/debug/lattice_trace.csv')):
        rows = list(csv.DictReader(open(f)))
        k = 0
        while k < len(rows):
            if rows[k]['lim'] in ('escape', 'nopath', 'ha') and float(rows[k]['v']) < 1.0:
                a = k
                while k < len(rows) and (rows[k]['lim'] in ('escape', 'nopath', 'ha', 'tight') and float(rows[k]['v']) < 1.5):
                    k += 1
                b = min(k, len(rows) - 1)
                dur = float(rows[b]['t']) - float(rows[a]['t'])
                kinds = Counter(r['lim'] for r in rows[a:b])
                before = rows[max(0, a - 15)]['lim']
                eps.append((dur, round(float(rows[a]['x'])), round(float(rows[a]['y'])), dict(kinds), before, f.split('/')[-3]))
            k += 1
eps.sort(key=lambda e: -e[0])
tot = sum(e[0] for e in eps)
print(f'episodes {len(eps)}, total {tot:.0f} s, mean {tot / max(1, len(eps)):.1f} s')
where = Counter((e[1], e[2]) for e in eps)
print('by place (count):', where.most_common(8))
dur_by = Counter()
for e in eps:
    dur_by[(e[1], e[2])] += e[0]
print('by place (seconds):', [(p, round(s)) for p, s in dur_by.most_common(8)])
for e in eps[:12]:
    print(f'{e[0]:5.1f} s at ({e[1]},{e[2]}) {e[3]} before={e[4]} {e[5]}')
