import json, sys
import numpy as np
# trace_tail.py [N] : last N trace rows with Frenet position and wall distance of the car centre
w = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[p['x_m'], p['y_m'], p['s_m'], p['psi_rad'], p['vx_mps']] for p in w])
rows = [l.strip().split(',') for l in open(sys.argv[3] if len(sys.argv) > 3 else '/tmp/lattice_trace.csv')]
hdr, rows = rows[0], rows[1:]
n = int(sys.argv[1]) if len(sys.argv) > 1 else 30
step = int(sys.argv[2]) if len(sys.argv) > 2 else 1
for r in rows[-n::step]:
    d = dict(zip(hdr, r)); x, y = float(d['x']), float(d['y'])
    i = np.argmin((X[:, 0] - x) ** 2 + (X[:, 1] - y) ** 2)
    dd = -np.sin(X[i, 3]) * (x - X[i, 0]) + np.cos(X[i, 3]) * (y - X[i, 1])
    print('s %5.2f d %5.2f v %4.2f cmd %4.2f vref %4.1f steer %6.3f Ld %4.2f kmax %5.2f vis %5.2f tight %6.3f found %s d_end %s' % (
        X[i, 2], dd, float(d['v']), float(d['cmd']), X[i, 4], float(d['steer']), float(d['Ld']), float(d['kmax']),
        float(d['vis']), float(d['tight']), d['found'], d['d_end']))
