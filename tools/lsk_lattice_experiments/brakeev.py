"""brakeev.py PREFIX : hard-brake events (cmd < v - 1.0) at speed: where, speed, steering, outcome counts by speed band."""
import sys, glob, csv, math
from collections import defaultdict
bands = defaultdict(int); where = defaultdict(int)
for f in glob.glob('/home/misys/shared_dir/claude_work/lattice_pp/results/' + sys.argv[1] + '_s*/debug/lattice_trace.csv'):
    rows = list(csv.DictReader(open(f)))
    last = -9
    for i, r in enumerate(rows):
        v, c, st = float(r['v']), float(r['cmd']), float(r['steer'])
        t = float(r['t'])
        if v > 4.0 and c < v - 1.0 and t - last > 1.0:
            last = t
            alat = v * v * abs(math.tan(st)) / 0.3302
            b = (int(v), 'alat>8' if alat > 8 else 'alat<=8')
            bands[b] += 1
            where[(round(float(r['x'])), round(float(r['y'])))] += 1
for k in sorted(bands):
    print(k, bands[k])
print(sorted(where.items(), key=lambda kv: -kv[1])[:12])
