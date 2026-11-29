p = '/home/misys/forza_ws/race_stack/particle_filter/particle_filter/particle_filter.py'
t = open(p).read()
old = """        self.downsampled_ranges = r
        self.lidar_initialized = True"""
new = """        self.downsampled_ranges = r
        self.scan_stamp = msg.header.stamp
        self.lidar_initialized = True"""
assert t.count(old) == 1; t = t.replace(old, new)
old = """                observation = np.copy(self.downsampled_ranges).astype(np.float32)"""
new = """                observation = np.copy(self.downsampled_ranges).astype(np.float32)
                obs_stamp = self.scan_stamp"""
assert t.count(old) == 1; t = t.replace(old, new)
old = """                self.state_lock.release()
                t2 = time.time()"""
new = """                # the estimate is fitted to this scan: stamp it with the scan time, not the publish time,
                # so consumers can propagate it to the present (one update takes tens of milliseconds)
                self.pose_stamp = obs_stamp
                self.state_lock.release()
                t2 = time.time()"""
assert t.count(old) == 1; t = t.replace(old, new)
old = """            ps = PoseStamped()
            ps.header.stamp = self.get_clock().now().to_msg()"""
new = """            ps = PoseStamped()
            ps.header.stamp = getattr(self, 'pose_stamp', None) or self.get_clock().now().to_msg()"""
assert t.count(old) == 1; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
