"""jitter.py RUN A.py B.py [T0 T1] : replay consecutive recorded states (no obstacles) through plan() of two versions;
compare the speed the path would allow (raceline/curvature/brake pass, as in the node) and its tick-to-tick jump.
Open loop: the car states are the recorded ones, only the plans differ. Private ROS_DOMAIN_ID required."""
import sys, os, csv, math, importlib.util
import numpy as np
import rclpy
assert os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0'), 'set a private ROS_DOMAIN_ID first'
WP = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'
rclpy.init(args=['--ros-args', '-p', f'waypoints_file:={WP}', '-p', 'start_delay:=-1', '-p', 'speed_scale:=0.95'])
def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path); m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m); return m.LatticePP()
def allowed(n, path):
    idx = n.frenet(path)[2]; dxy = np.diff(path, axis=0)
    hd = np.unwrap(np.arctan2(dxy[:, 1], dxy[:, 0]))
    kap = np.abs(np.gradient(hd)) / np.maximum(np.hypot(dxy[:, 0], dxy[:, 1]), 1e-3)
    vl = np.minimum(n.VX[idx[:-1]] * n.speed_scale, np.sqrt(n.a_lat / np.maximum(kap, 1e-3))); vl = np.append(vl, vl[-1])
    for j in range(len(vl) - 2, -1, -1): vl[j] = min(vl[j], math.sqrt(vl[j + 1] ** 2 + 2 * n.a_brake * 0.2))
    return float(vl[min(len(vl) - 1, 2)])
R = list(csv.DictReader(open(f'/home/misys/shared_dir/claude_work/lattice_pp/results/{sys.argv[1]}/debug/lattice_trace.csv')))
t0, t1 = (float(sys.argv[4]), float(sys.argv[5])) if len(sys.argv) > 5 else (-1e18, 1e18)
R = [r for r in R if t0 <= float(r['t']) <= t1 and float(r['v']) > 2.0]
res = {}
for f in sys.argv[2:4]:
    n = load(f, os.path.basename(f)[:-3]); n.obs_pts = np.zeros((0, 2)); n.escape = False
    sp = []
    for r in R:
        path = n.plan(float(r['x']), float(r['y']), float(r['yaw']), float(r['v']))[0]
        sp.append(allowed(n, path))
    sp = np.array(sp); res[f] = sp
    print(f'{os.path.basename(f):16s} ticks {len(sp)} allowed mean {sp.mean():.2f} median {np.median(sp):.2f} '
          f'p10 {np.percentile(sp, 10):.2f} mean |jump| {np.abs(np.diff(sp)).mean():.3f} jumps>1 m/s {int((np.abs(np.diff(sp)) > 1).sum())}')
a, b = res.values()
assert len(a) == len(b) and len(a) > 50
os._exit(0)
