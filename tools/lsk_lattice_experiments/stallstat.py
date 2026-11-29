"""Where and why the lattice found no path (development analysis of lattice.log 'no path' lines and trace)."""
import sys, re, glob, os, json, numpy as np
from collections import Counter
root = '/home/misys/shared_dir/claude_work/lattice_pp/results/'
wp = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))
for r in sys.argv[1:]:
    log = open(root + r + '/lattice.log').read()
    rows = re.findall(r"no path \{'s0': ([-\d.]+), 'd0': ([-\d.]+), 'n': (\d+), 'bound_ok': (\d+), 'best_clear': ([-\d.e]+), 'mem': (\d+)\} v ([\d.]+)", log)
    s0 = np.array([float(x[0]) for x in rows]); bo = np.array([int(x[3]) for x in rows]); bc = np.array([float(x[4]) for x in rows])
    # time stopped (cmd speed < 0.5) and time in recovery, from the trace
    tr = root + r + '/debug/lattice_trace.csv'
    stop = rec = tot = 0.0
    if os.path.exists(tr):
        a = np.genfromtxt(tr, delimiter=',', names=True)
        dt = np.diff(a['t'], prepend=a['t'][0]); dt = np.clip(dt, 0, 0.2)
        tot = dt.sum(); stop = dt[a['v'] < 0.3].sum(); rec = dt[(a['v'] >= 0.3) & (a['v'] < 1.2)].sum()
    print(f'== {r}: no-path diag lines {len(rows)}; trace {tot:.0f}s, v<0.3 for {stop:.0f}s, 0.3<=v<1.2 for {rec:.0f}s')
    if len(rows):
        h = Counter(np.round(s0).astype(int))
        print('   s0 (m) histogram:', sorted(h.items(), key=lambda kv: -kv[1])[:8])
        print(f'   bound_ok median {np.median(bo):.0f} (0 = every candidate leaves the corridor), best_clear median {np.median(bc):.3f}')
