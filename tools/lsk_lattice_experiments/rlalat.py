"""rlalat.py : lateral accel the raceline speed profile implies, and the lap time of
min(scale*VX, sqrt(a_lat/kappa)) with a braking/accel pass, for several a_lat and scales."""
import json, numpy as np
w = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
S = np.array([q['s_m'] for q in w]); K = np.abs(np.array([q['kappa_radpm'] for q in w])); VX = np.array([q['vx_mps'] for q in w])
AX = np.array([q.get('ax_mps2', 0) for q in w])
ay = VX ** 2 * K
print('raceline a_lat: max %.2f p95 %.2f, ax min %.2f max %.2f, vx max %.2f, lap %.2f s' % (ay.max(), np.percentile(ay, 95), AX.min(), AX.max(), VX.max(), np.sum(np.diff(S) / VX[:-1])))
for sc in (0.9, 0.95, 1.0):
    for al in (9.0, 10.0, 11.0):
        v = np.minimum(sc * VX, np.sqrt(al / np.maximum(K, 1e-3)))
        print(f'scale {sc} a_lat {al}: lap {np.sum(np.diff(S) / v[:-1]):.2f} s  (curv binds on {100*np.mean(np.sqrt(al/np.maximum(K,1e-3)) < sc*VX):.0f}% of points)')
