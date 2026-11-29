p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''        msg = AckermannDriveStamped()'''
new = '''        if not hasattr(self, '_trace'):
            self._trace = open('/tmp/lattice_trace.csv', 'w')
            self._trace.write('t,x,y,yaw,v,cmd,steer,Ld,kmax,vis,tight,found,d_end\\n')
        self._trace.write(f"{now:.3f},{x:.3f},{y:.3f},{yaw:.3f},{v:.2f},{speed:.2f},{steer:.3f},{Ld:.2f},"
                          f"{kmax:.2f},{getattr(self, 'vis_len', -1):.2f},{getattr(self, 'tight_k', -1):.3f},{int(found)},{dk[-1]:.2f}\\n")
        msg = AckermannDriveStamped()'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
