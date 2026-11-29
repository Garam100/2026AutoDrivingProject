"""wallcrash.py PREFIX... : last 2.5 s of trace before each wall collision near (6,-13.7)."""
import sys, glob, json, csv, re
for pre in sys.argv[1:]:
    for d in sorted(glob.glob('results/' + pre + '_s*')):
        txt = open(d + '/race.log', errors='ignore').read() if __import__('os').path.exists(d + '/race.log') else ''
        m = re.search(r'wall collision #1 at \(([-\d.]+), ([-\d.]+)\)', txt)
        if not m: continue
        cx, cy = float(m.group(1)), float(m.group(2))
        if not (5 < cx < 7 and -15 < cy < -12.5): continue
        rows = list(csv.DictReader(open(d + '/debug/lattice_trace.csv')))
        k = min(range(len(rows)), key=lambda i: (float(rows[i]['x']) - cx) ** 2 + (float(rows[i]['y']) - cy) ** 2)
        t1 = float(rows[k]['t'])
        print('==', d, cx, cy)
        for r in rows:
            if t1 - 2.5 <= float(r['t']) <= t1 + 0.1 and int(float(r['t']) * 10) % 2 == 0:
                print(' '.join(f"{c}={r[c]}" for c in ('t','x','y','v','cmd','steer','kmax','found','d_end','lim')))
