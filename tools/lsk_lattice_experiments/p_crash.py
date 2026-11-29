p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''        # speed: raceline profile, path curvature, braking toward the end of a blocked path
        dxy = np.diff(path, axis=0)'''
new = '''        # speed: raceline profile, path curvature, braking toward the end of a blocked path
        idx = self.frenet(path)[2]          # raceline index of every point of the path actually followed
        dxy = np.diff(path, axis=0)'''
assert old in t; t = t.replace(old, new)
# never let an exception kill the node: brake for that cycle and keep going
old = '''    def tick(self):
        if self.pose is None:
            return'''
new = '''    def tick(self):
        try:
            self._tick()
        except Exception as e:  # keep the node alive; command a stop for this cycle
            self.get_logger().error(f'tick failed: {e!r}')
            msg = AckermannDriveStamped(); msg.drive.speed = 0.0; msg.drive.steering_angle = 0.0
            self.drive_pub.publish(msg)

    def _tick(self):
        if self.pose is None:
            return'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
