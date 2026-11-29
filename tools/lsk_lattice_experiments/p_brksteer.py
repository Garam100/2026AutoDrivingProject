"""p_brksteer.py : v99 -> v106 (straight-line emergency braking: cap steering to a_y_brake when no plan is found)
and v107 (same cap also while the tight-gap limit brakes hard). Corner-entry braking (curv/brake limits) is untouched."""
src = open('lattice_v99.py').read()
def rep(s, a, b):
    assert s.count(a) == 1, a
    return s.replace(a, b)
P_DECL = "        self.w_clear = float(p('w_clear', 0.6).value)\n"
CLAMP = "        steer = max(-MAX_STEER, min(MAX_STEER, steer))\n"
def make(cond):
    s = rep(src, P_DECL, P_DECL + "        self.a_y_brake = float(p('a_y_brake', 3.0).value)\n")
    return rep(s, CLAMP, CLAMP + f"""        if self.a_y_brake > 0.0 and v > 3.0 and ({cond}):
            # full braking already uses nearly all tyre grip; steering on top spins the simulated car
            # (hard braking from 7 m/s with 0.06 rad turned it 0.7 rad into the wall), so brake straight
            smax = math.atan(WHEELBASE * self.a_y_brake / (v * v))
            steer = max(-smax, min(smax, steer))
            self.stats['brake_straight'] = self.stats.get('brake_straight', 0) + 1
""")
open('lattice_v106.py', 'w').write(make("not found"))
open('lattice_v107.py', 'w').write(make("not found or (self.lim_name == 'tight' and speed < v - 1.0)"))
print('ok')
