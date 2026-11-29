"""Which speed limiter was active while driving (development analysis of lattice_trace.csv)."""
import sys, json, numpy as np
wp = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))
def find(o):
    if isinstance(o, dict):
        if 'wpnts' in o: return o['wpnts']
        for v in o.values():
            r = find(v)
            if r: return r
    if isinstance(o, list):
        for v in o:
            r = find(v)
            if r: return r
W = wp['global_traj_wpnts_iqp']['wpnts']
X = np.array([w['x_m'] for w in W]); Y = np.array([w['y_m'] for w in W]); V = np.array([w['vx_mps'] for w in W])
tot = {}
for r in sys.argv[1:]:
    a = np.genfromtxt('/home/misys/shared_dir/claude_work/lattice_pp/results/' + r + '/debug/lattice_trace.csv', delimiter=',', names=True)
    dt = np.clip(np.diff(a['t'], append=a['t'][-1]), 0, 0.2)
    j = np.argmin((a['x'][:, None] - X[None]) ** 2 + (a['y'][:, None] - Y[None]) ** 2, axis=1)
    vref = 0.9 * V[j]
    cmd = a['cmd']; vis_cap = np.sqrt(np.maximum(0, 2 * 4.0 * (a['vis'] - 1.5))) + 1.0
    tight_cap = 1.0 + 15.0 * np.maximum(0, a['tight'])
    lab = np.full(len(a), 'raceline', dtype=object)
    lab[cmd < vref - 0.3] = 'other'
    lab[(np.abs(cmd - vis_cap) < 0.15) & (cmd < vref - 0.3)] = 'visibility'
    lab[(np.abs(cmd - tight_cap) < 0.15) & (cmd < vref - 0.3)] = 'tight_gap'
    lab[(np.abs(cmd - 2.5) < 0.01)] = 'clear<0.12'
    lab[(cmd <= 1.0 + 1e-6) & (cmd > 0)] = 'creep/ha'
    lab[cmd == 0] = 'stop'
    for k in set(lab):
        tot[k] = tot.get(k, 0) + dt[lab == k].sum()
    # time lost vs driving the raceline speed everywhere (rough: distance / speed)
s = sum(tot.values())
for k, v in sorted(tot.items(), key=lambda kv: -kv[1]):
    print(f'{k:12s} {v:7.1f} s  {100 * v / s:5.1f} %')
