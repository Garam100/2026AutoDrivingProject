p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
# development-only: log GT next to the estimate to measure localisation error (never used for control)
old = '''        self.laser_off = None  # base -> laser static offset (x, y, yaw)'''
new = '''        self.laser_off = None  # base -> laser static offset (x, y, yaw)
        self.log_gt = bool(p('log_gt_for_eval', False).value)   # development diagnostics only
        if self.log_gt and self.pose_source != 'gt':
            self.create_subscription(Odometry, '/car_state/odom_GT',
                                     lambda m: setattr(self, '_gt_dbg', (m.pose.pose.position.x, m.pose.pose.position.y,
                                                                         yaw_of(m.pose.pose.orientation))), qos)'''
assert old in t; t = t.replace(old, new)
old = '''            self._trace.write('t,x,y,yaw,v,cmd,steer,Ld,kmax,vis,tight,found,d_end\\n')'''
new = '''            self._trace.write('t,x,y,yaw,v,cmd,steer,Ld,kmax,vis,tight,found,d_end,pos_err,yaw_err\\n')'''
assert old in t; t = t.replace(old, new)
old = '''{getattr(self, 'tight_k', -1):.3f},{int(found)},{dk[-1]:.2f}\\n")'''
new = '''{getattr(self, 'tight_k', -1):.3f},{int(found)},{dk[-1]:.2f},{self._pose_err()}\\n")'''
assert old in t; t = t.replace(old, new)
old = '''    def report(self):'''
new = '''    def _pose_err(self):
        g = getattr(self, '_gt_dbg', None)
        if g is None or self.pose is None:
            return 'nan,nan'
        e = math.hypot(self.pose[0] - g[0], self.pose[1] - g[1])
        ey = math.atan2(math.sin(self.pose[2] - g[2]), math.cos(self.pose[2] - g[2]))
        return f'{e:.3f},{ey:.3f}'

    def report(self):'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
