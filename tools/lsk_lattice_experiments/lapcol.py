"""lapcol.py PREFIX... : for each collision: seconds since the last lap line (obstacle re-placement), place,
and whether the planner had no path / max speed in the 2 s before."""
import sys, glob, re, csv, os
for pre in sys.argv[1:]:
    for d in sorted(glob.glob('results/' + pre + '_s*')):
        if not os.path.exists(d + '/race.log'): continue
        last = None
        for line in open(d + '/race.log', errors='ignore'):
            m = re.search(r'\[(\d+\.\d+)\] \[scorer\]: lap \d+ ', line)
            if m: last = float(m.group(1))
            m = re.search(r'\[(\d+\.\d+)\] \[scorer\]: (\w+) collision #1 at \(([-\d.]+), ([-\d.]+)\) on lap (\d+)', line)
            if m:
                tc = float(m.group(1)); dt = tc - last if last else -1
                rows = list(csv.DictReader(open(d + '/debug/lattice_trace.csv')))
                cx, cy = float(m.group(3)), float(m.group(4))
                k = min(range(len(rows)), key=lambda i: (float(rows[i]['x']) - cx) ** 2 + (float(rows[i]['y']) - cy) ** 2)
                t1 = float(rows[k]['t']); win = [r for r in rows if t1 - 2 <= float(r['t']) <= t1]
                nop = sum(r['lim'] == 'nopath' for r in win); vmax = max(float(r['v']) for r in win)
                print(f'{d[8:]:22s} {m.group(2):8s} ({cx:5.1f},{cy:6.1f}) lap {m.group(5)} t_since_lapline {dt:5.2f}s nopath_rows {nop:3d} vmax {vmax:.1f}')
