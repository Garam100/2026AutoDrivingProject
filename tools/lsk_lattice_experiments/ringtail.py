import sys, glob, os, numpy as np
r = sys.argv[1]; cx, cy = float(sys.argv[2]), float(sys.argv[3]); n = int(sys.argv[4]) if len(sys.argv) > 4 else 10
fs = sorted(glob.glob('/home/misys/shared_dir/claude_work/lattice_pp/results/' + r + '/debug/lattice_ring_*.npz'), key=os.path.getmtime)[-n:]
for f in fs:
    z = np.load(f, allow_pickle=True)
    p = z['pose']; path = z['path']; o = z['obs']
    near = int((np.hypot(o[:, 0] - cx, o[:, 1] - cy) < 0.6).sum()) if len(o) else 0
    dpath = np.hypot(path[:, 0] - cx, path[:, 1] - cy).min() if len(path) else -1
    print(f"t {float(z['t']):.2f} pose ({p[0]:.2f},{p[1]:.2f},{np.arctan2(np.sin(p[2]), np.cos(p[2])):.2f}) v {float(z['speed']):.2f} "
          f"steer {float(z['steer']):.3f} ha {int(z['ha'])} nobs {len(o)} obs_near_hit {near} path_min_dist_to_hit {dpath:.2f} dist_car_hit {np.hypot(p[0]-cx, p[1]-cy):.2f}")
