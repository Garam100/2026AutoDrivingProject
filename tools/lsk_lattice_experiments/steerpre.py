"""steerpre.py PREFIX... : max commanded lateral accel in the 1.2 s before each fast (v>4) collision vs the 99th pct overall."""
import sys, glob, csv, math, re, os
L = 0.3302; allv = []
for pre in sys.argv[1:]:
    for d in sorted(glob.glob('results/' + pre + '_s*')):
        rows = list(csv.DictReader(open(d + '/debug/lattice_trace.csv')))
        A = [float(r['v']) ** 2 * math.tan(abs(float(r['steer']))) / L for r in rows]
        allv += A
        m = re.search(r'collision #1 at \(([-\d.]+), ([-\d.]+)\)', open(d + '/race.log', errors='ignore').read())
        if not m: continue
        cx, cy = float(m.group(1)), float(m.group(2))
        k = min(range(len(rows)), key=lambda i: (float(rows[i]['x']) - cx) ** 2 + (float(rows[i]['y']) - cy) ** 2)
        t1 = float(rows[k]['t'])
        w = [i for i in range(len(rows)) if t1 - 1.2 <= float(rows[i]['t']) <= t1]
        if max(float(rows[i]['v']) for i in w) < 4: continue
        i = max(w, key=lambda i: A[i])
        print(f"{d[8:]:22s} max cmd a_lat {A[i]:5.1f} at v {rows[i]['v']} steer {rows[i]['steer']} lim {rows[i]['lim']}")
allv.sort(); print('overall pct 95/99/99.5:', [round(allv[int(len(allv) * q)], 1) for q in (0.95, 0.99, 0.995)])
