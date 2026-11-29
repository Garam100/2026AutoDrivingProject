p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
for topic_line in ["self.create_subscription(Odometry, '/car_state/odom_GT', self.odom_cb, 50, callback_group=sens)",
                   "self.create_subscription(PoseStamped, '/pf/viz/inferred_pose', self.pf_cb, 50, callback_group=sens)",
                   "self.create_subscription(Odometry, '/early_fusion/odom', self.speed_cb, 50, callback_group=sens)"]:
    assert topic_line in t
    t = t.replace(topic_line, topic_line.replace(", 50, callback_group=sens)", ", qos, callback_group=sens)"))
# qos must exist before these subscriptions: move its definition up
old = "        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)\n"
assert old in t
t = t.replace(old, "")
t = t.replace("        sens = ReentrantCallbackGroup()\n", "        sens = ReentrantCallbackGroup()\n" + old, 1)
old = '''            try:
                tf = self.tf_buffer.lookup_transform('map', scan.header.frame_id, scan.header.stamp)
            except Exception:
                tf = None'''
new = '''            try:
                tf = self.tf_buffer.lookup_transform('map', scan.header.frame_id, scan.header.stamp,
                                                     timeout=rclpy.duration.Duration(seconds=0.03))
            except Exception:
                try:
                    tf = self.tf_buffer.lookup_transform('map', scan.header.frame_id, rclpy.time.Time())
                except Exception:
                    tf = None'''
assert old in t; t = t.replace(old, new)
t = t.replace("import rclpy\n", "import rclpy\nimport rclpy.duration\n", 1)
open(p, 'w').write(t)
print('patched')
