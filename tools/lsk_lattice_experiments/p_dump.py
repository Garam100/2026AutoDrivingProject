p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''            if now - getattr(self, '_last_diag', 0.0) > 1.0:
                self._last_diag = now
                self.get_logger().warn(f'no path {self.diag} v {v:.2f}')'''
new = '''            if now - getattr(self, '_last_diag', 0.0) > 1.0:
                self._last_diag = now
                self.get_logger().warn(f'no path {self.diag} v {v:.2f}')
                try:  # debug snapshot for offline analysis
                    np.savez('/tmp/lattice_nopath_%d.npz' % int(now * 10), obs=getattr(self, 'obs_pts', np.zeros((0, 2))),
                             mem=self.mem_pts, pose=np.array(self.pose), path=path)
                except Exception:
                    pass'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
