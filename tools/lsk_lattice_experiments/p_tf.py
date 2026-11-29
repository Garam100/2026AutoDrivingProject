p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
# single-threaded executor again
old = '''    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    try:
        ex.spin()'''
new = '''    try:
        rclpy.spin(n)'''
assert old in t; t = t.replace(old, new)
# TF listener with its own thread
old = "self.tf_buffer = tf2_ros.Buffer(); self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)"
new = "self.tf_buffer = tf2_ros.Buffer(); self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=True)"
assert old in t; t = t.replace(old, new)
# project the scan with the map->laser transform at the scan time when available
old = '''        px, py, pyaw = self.pose_at(ts)
        lx, ly, lyaw = self.laser_off
        ox = px + math.cos(pyaw) * lx - math.sin(pyaw) * ly
        oy = py + math.sin(pyaw) * lx + math.cos(pyaw) * ly
        yaw = pyaw + lyaw'''
new = '''        tf = None
        if self.use_tf_scan:
            try:
                tf = self.tf_buffer.lookup_transform('map', scan.header.frame_id, scan.header.stamp)
            except Exception:
                tf = None
        if tf is not None:
            ox, oy = tf.transform.translation.x, tf.transform.translation.y
            yaw = yaw_of(tf.transform.rotation)
        else:
            px, py, pyaw = self.pose_at(ts)
            lx, ly, lyaw = self.laser_off
            ox = px + math.cos(pyaw) * lx - math.sin(pyaw) * ly
            oy = py + math.sin(pyaw) * lx + math.cos(pyaw) * ly
            yaw = pyaw + lyaw
        self.tf_used = tf is not None'''
assert old in t; t = t.replace(old, new)
t = t.replace("        self.box_side = float(p('box_side', 0.30).value)",
              "        self.box_side = float(p('box_side', 0.30).value)\n        self.use_tf_scan = bool(p('use_tf_scan', True).value)")
t = t.replace("self.get_logger().info(f'align wall_frac {al[0]:.2f} scan-pose dt {al[1]*1000:.1f} ms median_wd {al[2]:.3f}')",
              "self.get_logger().info(f'align wall_frac {al[0]:.2f} scan-pose dt {al[1]*1000:.1f} ms median_wd {al[2]:.3f} tf {getattr(self, \"tf_used\", None)}')")
open(p, 'w').write(t)
print('patched')
