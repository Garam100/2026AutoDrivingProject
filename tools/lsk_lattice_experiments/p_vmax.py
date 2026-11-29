import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()
old = """        lims = {'raceline': v_rl, 'curv': v_cv, 'brake': speed}"""
new = """        lims = {'raceline': v_rl, 'curv': v_cv, 'brake': speed}
        # localisation degrades above ~8 m/s (jumps at the end of the long straight); cap the top speed
        lims['vmax'] = self.v_max
        speed = min(speed, self.v_max)"""
assert t.count(old) == 1, 'lims'
t = t.replace(old, new)
old = "        order = ['escape', 'ha', 'tight', 'vcap', 'vis', 'curv', 'raceline', 'brake']"
assert t.count(old) == 1
t = t.replace(old, "        order = ['escape', 'ha', 'tight', 'vcap', 'vis', 'vmax', 'curv', 'raceline', 'brake']")
old = "        self.ha_lookahead = float(p('ha_lookahead', 0.3).value)"
assert t.count(old) == 1
t = t.replace(old, old + "\n        self.v_max = float(p('v_max', 7.0).value)")
open(dst, 'w').write(t)
print('patched')
