"""eq_plan.py A.py B.py : plan() of two node versions must return identical results on many states.
Run with a private ROS_DOMAIN_ID so the nodes cannot talk to a running simulation."""
import sys, os, time, importlib.util
import numpy as np
import rclpy
assert os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0'), 'set a private ROS_DOMAIN_ID first'
WP = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'
rclpy.init(args=['--ros-args', '-p', f'waypoints_file:={WP}', '-p', 'start_delay:=-1'])


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path); m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m); return m.LatticePP()


A, B = load(sys.argv[1], 'a'), load(sys.argv[2], 'b')
rng = np.random.default_rng(1)
ta = tb = 0.0; N = 60
for k in range(N):
    i0 = int(rng.integers(len(A.S))); v = float(rng.uniform(0.5, 7.5))
    d0 = float(rng.uniform(-0.3, 0.3)); dyaw = float(rng.uniform(-0.3, 0.3))
    x, y = A.cart(np.array([A.S[i0]]), np.array([d0]))[0]; yaw = float(A.PSI[i0]) + dyaw
    boxes = []
    for _ in range(int(rng.integers(0, 4))):
        c = A.cart(np.array([A.S[i0] + rng.uniform(1.0, 6.0)]), np.array([rng.uniform(-0.8, 0.8)]))[0]
        boxes += [[c[0] + a, c[1] + b] for a in np.linspace(-.15, .15, 11) for b in (-.15, .15)]
    obs = np.array(boxes) if boxes else np.zeros((0, 2))
    for n_ in (A, B):
        n_.obs_pts = obs; n_.escape = bool(k % 7 == 0); n_.prev_target = 0.0
    t0 = time.perf_counter(); ra = A.plan(x, y, yaw, v); t1 = time.perf_counter(); rb = B.plan(x, y, yaw, v); t2 = time.perf_counter()
    ta += t1 - t0; tb += t2 - t1
    for u, w in zip(ra, rb):
        assert np.array_equal(np.asarray(u), np.asarray(w)), f'state {k}: results differ'
    assert A.tight_k == B.tight_k and A.plan_vcap == B.plan_vcap and A.diag == B.diag, f'state {k}: side outputs differ'
print(f'IDENTICAL on {N} states; plan mean A {1000 * ta / N:.1f} ms, B {1000 * tb / N:.1f} ms')
os._exit(0)
