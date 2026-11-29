"""prof2.py FILE : line-level hot spots of plan() and obstacle_outlines() (private ROS_DOMAIN_ID required)."""
import sys, os, importlib.util, cProfile, pstats, time
import numpy as np
import rclpy
assert os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0')
WP = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'
rclpy.init(args=['--ros-args', '-p', f'waypoints_file:={WP}', '-p', 'start_delay:=-1'])
spec = importlib.util.spec_from_file_location('n', sys.argv[1]); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
A = m.LatticePP()
rng = np.random.default_rng(2)
states = []
for k in range(30):
    i0 = int(rng.integers(len(A.S))); v = float(rng.uniform(2, 7))
    x, y = A.X[i0]; yaw = float(A.PSI[i0])
    c = A.cart(np.array([A.S[i0] + 3.0]), np.array([0.2]))[0]
    obs = np.array([[c[0] + a, c[1] + b] for a in np.linspace(-.15, .15, 11) for b in (-.15, .15)])
    states.append((x, y, yaw, v, obs))
# remembered hits for obstacle_outlines: two boxes worth of noisy points plus wall-ish streak
mem = np.concatenate([states[0][4] + rng.normal(0, 0.01, states[0][4].shape) for _ in range(6)])
pr = cProfile.Profile(); pr.enable()
t0 = time.perf_counter()
for x, y, yaw, v, obs in states:
    A.obs_pts = obs; A.plan(x, y, yaw, v)
t1 = time.perf_counter()
A.mem_pts = mem; A.mem_t = np.full(len(mem), 1.0); A.sensor = np.array(states[0][:2])
for _ in range(30):
    A.obstacle_outlines()
t2 = time.perf_counter()
pr.disable()
print(f'plan {1000 * (t1 - t0) / 30:.1f} ms, outlines ({len(mem)} pts) {1000 * (t2 - t1) / 30:.1f} ms')
pstats.Stats(pr).sort_stats('tottime').print_stats(14)
os._exit(0)
