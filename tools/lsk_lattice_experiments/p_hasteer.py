"""p_hasteer.py : v99 -> v108 : the first (safe-margin) Hybrid A* pass plans with steering lock ha_steer_safe < max,
so pure pursuit keeps steering headroom to correct; the fallback pass keeps full lock (crash: saturated at 0.419 for 0.9 s)."""
src = open('lattice_v99.py').read()
def rep(s, a, b):
    assert s.count(a) == 1, a
    return s.replace(a, b)
s = rep(src, "        self.ha_margin_safe = float(p('ha_margin_safe', 0.06).value)\n",
        "        self.ha_margin_safe = float(p('ha_margin_safe', 0.06).value)\n        self.ha_steer_safe = float(p('ha_steer_safe', 0.34).value)\n")
s = rep(s, "        for margin, budget in ((self.ha_margin_safe, 0.5 * self.ha_budget), (self.ha_margin, self.ha_budget)):\n",
        "        for margin, budget, smax in ((self.ha_margin_safe, 0.5 * self.ha_budget, self.ha_steer_safe), (self.ha_margin, self.ha_budget, None)):\n")
s = rep(s, "goal_prog=self.ha_goal, margin=margin, budget=budget)", "goal_prog=self.ha_goal, margin=margin, budget=budget, steer_max=smax)")
open('lattice_v108.py', 'w').write(s); print('ok')
