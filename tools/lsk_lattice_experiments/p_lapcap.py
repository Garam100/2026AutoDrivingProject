"""p_lapcap.py SRC DST : after every lap boundary (obstacles re-placed), cap the speed until the car has
driven lap_dist metres -- new boxes appear from 5 m ahead of the car at that moment."""
import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()


def rep(old, new):
    global t
    assert t.count(old) == 1, old[:60]
    t = t.replace(old, new)


rep("""    def lap_cb(self, m):
        # obstacles are re-spawned every lap
        self.mem_pts = np.zeros((0, 2)); self.mem_t = np.zeros(0)
""", """    def lap_cb(self, m):
        # obstacles are re-spawned every lap
        self.mem_pts = np.zeros((0, 2)); self.mem_t = np.zeros(0)
        self._lap_event = True
""")
rep("""        lims['vcap'] = getattr(self, 'plan_vcap', 99.0)""",
    """        # the race manager re-places the boxes the moment the car crosses the start line, from 5 m ahead of
        # it: until the car has covered lap_dist since then, drive at a speed it can still swerve or stop at
        if getattr(self, '_lap_event', False):
            self._lap_event = False
            self._lap_pos = (x, y)
        lp = getattr(self, '_lap_pos', None)
        if lp is not None:
            if math.hypot(x - lp[0], y - lp[1]) < self.lap_dist:
                lims['lap'] = self.lap_v
                speed = min(speed, self.lap_v)
            else:
                self._lap_pos = None
        lims['vcap'] = getattr(self, 'plan_vcap', 99.0)""")
rep("""        order = ['escape', 'ha', 'tight', 'vcap', 'vis', 'curv', 'raceline', 'brake']""",
    """        order = ['escape', 'ha', 'tight', 'lap', 'vcap', 'vis', 'curv', 'raceline', 'brake']""")
rep("""        self.start_delay = float(p('start_delay', 10.0).value)""",
    """        self.start_delay = float(p('start_delay', 10.0).value)
        self.lap_v = float(p('lap_v', 5.0).value)        # speed right after the obstacles are re-placed
        self.lap_dist = float(p('lap_dist', 10.0).value)""")
open(dst, 'w').write(t)
print('patched')
