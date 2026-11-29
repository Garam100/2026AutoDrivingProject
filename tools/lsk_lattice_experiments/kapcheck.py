"""kapcheck.py FILE : in the hairpin, curvature of constant-offset paths as the planner computes it
(discrete heading gradient on the interpolated raceline frame) vs the exact offset curvature
kappa / (1 - kappa d) from the waypoint file. Private ROS_DOMAIN_ID required."""
import sys, os, json, importlib.util
import numpy as np
import rclpy
assert os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0')
WP = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'
rclpy.init(args=['--ros-args', '-p', f'waypoints_file:={WP}', '-p', 'start_delay:=-1'])
spec = importlib.util.spec_from_file_location('n', sys.argv[1]); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
A = m.LatticePP()
w = json.load(open(WP))['global_traj_wpnts_iqp']['wpnts']
K = np.array([q['kappa_radpm'] for q in w]); S = np.array([q['s_m'] for q in w])
print('ds_wp', A.ds_wp, 'waypoints', len(S))
ss = np.arange(0.0, 8.0 + 1e-9, 0.2)
for s0 in (17.0, 19.0, 21.0):
    print(f'== s0 {s0}: exact raceline kappa max over [s0, s0+8] {np.abs(K[(S >= s0) & (S <= s0 + 8)]).max():.3f}')
    for d in (-0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3):
        base, nrm = A._frame(s0 + ss)
        xy = base + nrm * d
        hd = np.arctan2(np.gradient(xy[:, 1]), np.gradient(xy[:, 0]))
        kap = np.abs(np.gradient(np.unwrap(hd))) / 0.2
        kr = np.interp(s0 + ss, S, K)
        exact = np.abs(kr / (1 - kr * d))
        print(f'  d {d:+.1f}: planner kap max {kap[1:].max():.3f}  exact max {exact[1:].max():.3f}  '
              f'planner>1.34 at {int((kap[1:] > 1.34).sum())} pts, exact>1.34 at {int((exact[1:] > 1.34).sum())}')
os._exit(0)
