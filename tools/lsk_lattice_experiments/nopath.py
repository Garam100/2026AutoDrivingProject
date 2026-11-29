import glob, json, math, sys
import numpy as np
# nopath.py : compare no-path snapshots with obstacle placement from the spawner log label (offline analysis only)
w = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[p['x_m'], p['y_m'], p['s_m'], p['psi_rad']] for p in w])


def fr(pts):
    pts = np.atleast_2d(pts)
    i = np.argmin(((X[None, :, :2] - pts[:, None, :]) ** 2).sum(-1), axis=1)
    rel = pts - X[i, :2]
    d = -np.sin(X[i, 3]) * rel[:, 0] + np.cos(X[i, 3]) * rel[:, 1]
    return X[i, 2], d


for f in sorted(glob.glob((sys.argv[2] if len(sys.argv) > 2 else '/tmp') + '/lattice_nopath_*.npz'))[:int(sys.argv[1]) if len(sys.argv) > 1 else 6]:
    z = np.load(f)
    ps, pd = fr(z['pose'][:2])
    print(f[-20:], 'car s %.2f d %.2f yaw %.2f' % (ps[0], pd[0], z['pose'][2]), 'mem', len(z['mem']), 'obs', len(z['obs']))
    if len(z['obs']):
        os_, od = fr(z['obs'])
        ahead = ((os_ - ps[0]) % 48.78) < 4
        if ahead.any():
            # summarise outline points ahead in 0.5 m s-bins
            for b in np.unique(np.floor(os_[ahead] * 2) / 2):
                m = ahead & (np.floor(os_ * 2) / 2 == b)
                print('   s %.1f d range %.2f .. %.2f (%d pts)' % (b, od[m].min(), od[m].max(), m.sum()))
    if len(z['mem']):
        ms, md = fr(z['mem'])
        ahead = ((ms - ps[0]) % 48.78) < 4
        if ahead.any():
            print('   raw hits ahead: s %.2f..%.2f d %.2f..%.2f (%d)' % (ms[ahead].min(), ms[ahead].max(), md[ahead].min(), md[ahead].max(), ahead.sum()))
    pth_s, pth_d = fr(z['path'][::5])
    print('   chosen path d:', np.round(pth_d, 2))
