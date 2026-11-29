"""prof_plan.py FILE : time LatticePP.plan() offline (map + raceline loaded, no simulator, nothing spun).
A 0.3 m box sits on the raceline 3 m ahead of the car; the car drives at 5 m/s on the raceline."""
import sys, time, math, importlib.util, cProfile, pstats
import numpy as np
import rclpy
spec = importlib.util.spec_from_file_location('node', sys.argv[1]); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
WP = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'
rclpy.init(args=['--ros-args', '-p', f'waypoints_file:={WP}', '-p', 'start_delay:=-1'])
n = m.LatticePP()
i0 = 60                                    # a raceline index on a straight-ish part
x, y = n.X[i0]; yaw = float(n.PSI[i0])
bx = n.cart(np.array([n.S[i0] + 3.0]), np.array([0.0]))[0]
sq = np.array([[bx[0] + a, bx[1] + b] for a in np.linspace(-.15, .15, 11) for b in (-.15, .15)] +
              [[bx[0] + a, bx[1] + b] for a in (-.15, .15) for b in np.linspace(-.15, .15, 11)])
n.obs_pts = sq
for _ in range(5):
    n.plan(x, y, yaw, 5.0)
t0 = time.perf_counter(); N = 40
for _ in range(N):
    out = n.plan(x, y, yaw, 5.0)
print(f'plan mean {1000 * (time.perf_counter() - t0) / N:.1f} ms  found {out[5]}  candidates {n.diag.get("n")}')
pr = cProfile.Profile(); pr.enable()
for _ in range(20):
    n.plan(x, y, yaw, 5.0)
pr.disable()
pstats.Stats(pr).sort_stats('tottime').print_stats(12)
