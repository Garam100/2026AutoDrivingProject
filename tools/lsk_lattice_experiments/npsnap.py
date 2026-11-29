"""npsnap.py RUN [N] : last N no-path snapshots of a run: pose, obstacle-point clusters (frenet s, d) and the
track half-widths there, plus the obstacles the spawner placed (race.log). Offline analysis only."""
import sys, glob, os, re, json, numpy as np
run = sys.argv[1]; N = int(sys.argv[2]) if len(sys.argv) > 2 else 3
R = '/home/misys/shared_dir/claude_work/lattice_pp/results/' + run
w = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[p['x_m'], p['y_m'], p['s_m'], p['psi_rad'], p['d_left'], p['d_right']] for p in w])


def fr(pts):
    pts = np.atleast_2d(pts)
    i = np.argmin(((X[None, :, :2] - pts[:, None, :]) ** 2).sum(-1), axis=1)
    rel = pts - X[i, :2]
    d = -np.sin(X[i, 3]) * rel[:, 0] + np.cos(X[i, 3]) * rel[:, 1]
    return X[i, 2], d, X[i, 4], X[i, 5]


for f in sorted(glob.glob(R + '/debug/lattice_nopath_*.npz'), key=os.path.getmtime)[-N:]:
    z = np.load(f, allow_pickle=True)
    pose = z['pose']; obs = z['obs']
    s, d, dl, dr = fr(pose[:2])
    print(f'== {os.path.basename(f)} pose ({pose[0]:.2f},{pose[1]:.2f},{pose[2]:.2f}) s {s[0]:.2f} d {d[0]:.2f}  obs pts {len(obs)}')
    if len(obs):
        os_, od, odl, odr = fr(obs)
        for sb in np.unique(np.round(os_)):
            m = np.round(os_) == sb
            print(f'   s~{sb:5.1f}: {m.sum():3d} pts d [{od[m].min():+.2f},{od[m].max():+.2f}]  track d in [-{odr[m].mean():.2f},+{odl[m].mean():.2f}]')
spawn = [l.strip()[-160:] for l in open(R + '/race.log') if 'obstacles —' in l]
print('\n'.join(spawn[-3:]))
