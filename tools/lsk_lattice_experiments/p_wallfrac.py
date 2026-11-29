p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''        s, d, i = self.frenet(hits)
        inside = (d < self.DL[i] + 0.3) & (d > -self.DR[i] - 0.3) & (self.wall_dist(hits) > 0.12)'''
new = '''        s, d, i = self.frenet(hits)
        wdh = self.wall_dist(hits)
        h = getattr(self, 'pose_hist', None)
        self.align = (float(np.mean(wdh < 0.12)), (ts - h[-1][0]) if h else 0.0, float(np.median(wdh)))
        inside = (d < self.DL[i] + 0.3) & (d > -self.DR[i] - 0.3) & (wdh > 0.12)'''
assert old in t; t = t.replace(old, new)
old = '''        self.get_logger().info(f"ticks {self.stats['ticks']} no_path {self.stats['no_path']} "'''
new = '''        al = getattr(self, 'align', None)
        if al:
            self.get_logger().info(f'align wall_frac {al[0]:.2f} scan-pose dt {al[1]*1000:.1f} ms median_wd {al[2]:.3f}')
        self.get_logger().info(f"ticks {self.stats['ticks']} no_path {self.stats['no_path']} "'''
assert old in t; t = t.replace(old, new)
t = t.replace("self.create_timer(5.0, self.report)", "self.create_timer(1.0, self.report)")
open(p, 'w').write(t)
print('patched')
