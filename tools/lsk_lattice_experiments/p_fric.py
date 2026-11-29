"""p_fric.py SRC DST : friction-circle command shaping. 17 of 39 collisions (hh/gg A/Bs) were wall hits
0.3-1.7 s after the lap line at 6-8.7 m/s: a newly placed obstacle -> no path / low speed cap -> speed
command 0 (simulator brakes at its 9.5 m/s^2 clip, ~92 % of mu*g) while steering -> the car spins into the
wall. Share the grip: steering limited to a_fric lateral, braking limited to what is left of the circle."""
import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()
def rep(old, new):
    global t
    assert t.count(old) == 1, old[:70]
    t = t.replace(old, new)
rep("""        self.a_lat = float(p('a_lat', 9.0).value)""",
    """        self.a_lat = float(p('a_lat', 9.0).value)
        # friction circle of the simulated car (mu*g ~ 10.3) and the gain of its speed loop (brake ~ 19 * dv)
        self.a_fric = float(p('a_fric', 10.0).value)
        self.brake_gain = float(p('brake_gain', 19.0).value)""")
rep("""        steer = max(-MAX_STEER, min(MAX_STEER, steer))
""", """        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        if v > 3.0 and self.a_fric > 0.0:
            # share the grip between turning and braking so hard braking while steering does not spin the car
            smax = math.atan(WHEELBASE * self.a_fric / (v * v))
            steer = max(-smax, min(smax, steer))
            a_y = v * v * abs(math.tan(steer)) / WHEELBASE
            a_x = math.sqrt(max(self.a_fric ** 2 - a_y ** 2, 9.0))     # always keep >= 3 m/s^2 of braking
            speed = max(speed, v - a_x / self.brake_gain)
""")
open(dst, 'w').write(t)
print('patched')
