"""crashwin.py RUN... : trace rows in the 1.2 s before the first collision (position from race.log), every other row."""
import sys, re, csv, numpy as np
for run in sys.argv[1:]:
    d = '/home/misys/shared_dir/claude_work/lattice_pp/results/' + run
    m = re.search(r'collision #1 at \(([-\d.]+), ([-\d.]+)\)', open(d + '/race.log').read())
    if not m: continue
    cx, cy = float(m.group(1)), float(m.group(2))
    R = list(csv.DictReader(open(d + '/debug/lattice_trace.csv')))
    dist = [np.hypot(float(r['x']) - cx, float(r['y']) - cy) for r in R]
    k = max(i for i, q in enumerate(dist) if q < 0.3)   # last pass near the collision point
    k = min(i for i in range(k, -1, -1) if all(dist[j] < 0.3 for j in range(i, k + 1)))
    t0 = float(R[k]['t']); print(f'== {run} collision ({cx},{cy})')
    for r in R[max(0, k - 40):k + 1:2]:
        if float(r['t']) > t0 - 1.2:
            print(f"  t {float(r['t']) - t0:+.2f} xy ({float(r['x']):.2f},{float(r['y']):.2f}) yaw {float(r['yaw']):+.2f} v {float(r['v']):.2f} cmd {float(r['cmd']):.2f} steer {float(r['steer']):+.3f} tight {float(r['tight']):+.2f} {r['lim']}")
