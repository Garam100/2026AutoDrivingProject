p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
t = t.replace("from rclpy.node import Node\n",
              "from rclpy.node import Node\nfrom rclpy.executors import MultiThreadedExecutor\nfrom rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup\n", 1)
# sensor callbacks in their own group so the planner tick cannot starve them
old = '''        if self.pose_source == 'gt':
            self.create_subscription(Odometry, '/car_state/odom_GT', self.odom_cb, 10)
        else:
            self.create_subscription(PoseStamped, '/pf/viz/inferred_pose', self.pf_cb, 10)
            self.create_subscription(Odometry, '/early_fusion/odom', self.speed_cb, 10)'''
new = '''        sens = ReentrantCallbackGroup()
        if self.pose_source == 'gt':
            self.create_subscription(Odometry, '/car_state/odom_GT', self.odom_cb, 50, callback_group=sens)
        else:
            self.create_subscription(PoseStamped, '/pf/viz/inferred_pose', self.pf_cb, 50, callback_group=sens)
            self.create_subscription(Odometry, '/early_fusion/odom', self.speed_cb, 50, callback_group=sens)'''
assert old in t; t = t.replace(old, new)
old = '''        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos)
        self.create_subscription(Int32, '/sim/lap_count', self.lap_cb, 10)'''
new = '''        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos, callback_group=sens)
        self.create_subscription(Int32, '/sim/lap_count', self.lap_cb, 10, callback_group=sens)'''
assert old in t; t = t.replace(old, new)
t = t.replace("        self.create_timer(1.0 / 40.0, self.tick)",
              "        self.create_timer(1.0 / 40.0, self.tick, callback_group=MutuallyExclusiveCallbackGroup())")
t = t.replace("        self.create_timer(1.0, self.report)",
              "        self.create_timer(1.0, self.report, callback_group=MutuallyExclusiveCallbackGroup())")
# extrapolate when the scan is newer than the last pose
old = '''        if j >= len(h):
            return h[-1][1:]'''
new = '''        if j >= len(h):
            last = h[-1]
            dt = min(0.15, ts - last[0])
            if len(h) >= 2 and dt > 0:
                prev = h[-2]
                span = max(last[0] - prev[0], 1e-3)
                vx, vy = (last[1] - prev[1]) / span, (last[2] - prev[2]) / span
                wz = math.atan2(math.sin(last[3] - prev[3]), math.cos(last[3] - prev[3])) / span
                return (last[1] + vx * dt, last[2] + vy * dt, last[3] + wz * dt)
            return last[1:]'''
assert old in t; t = t.replace(old, new)
old = '''    n = LatticePP()
    try:
        rclpy.spin(n)'''
new = '''    n = LatticePP()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    try:
        ex.spin()'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
