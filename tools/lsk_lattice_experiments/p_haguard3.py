import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()
old = """        if getattr(self, 'ha_path', None) is not None:
            lims['ha'] = self.ha_speed
            speed = min(speed, self.ha_speed)"""
new = """        # clearance of the current body to every obstacle point (none excluded)
        obs_all = getattr(self, 'obs_pts', np.zeros((0, 2)))
        if len(obs_all):
            cc = np.stack([x + CIRCLE_OFFS * math.cos(yaw), y + CIRCLE_OFFS * math.sin(yaw)], 1)
            body_clear = float(np.min(np.hypot(obs_all[:, None, 0] - cc[None, :, 0], obs_all[:, None, 1] - cc[None, :, 1]))) - CIRCLE_R
        else:
            body_clear = 9.0
        prev_clear = getattr(self, '_body_clear', 9.0)
        self._body_clear = body_clear
        if getattr(self, 'ha_path', None) is not None:
            lims['ha'] = self.ha_speed
            speed = min(speed, self.ha_speed)
            if body_clear < self.ha_guard_clear and prev_clear - body_clear > self.ha_guard_drop:
                # recovery paths run at full lock round boxes only partly seen at the corner; when the rest
                # of a box shows up right next to the body (clearance drops at once), the old path goes
                # through it: stop and search again from here instead of driving on
                speed = 0.0
                self.ha_path = None
                self._ha_try = 0.0
                self.stats['ha_guard'] = self.stats.get('ha_guard', 0) + 1"""
assert t.count(old) == 1, 'ha'
t = t.replace(old, new)
old = "        self.ha_lookahead = float(p('ha_lookahead', 0.3).value)"
assert t.count(old) == 1
t = t.replace(old, old + "\n        self.ha_guard_clear = float(p('ha_guard_clear', 0.02).value)\n        self.ha_guard_drop = float(p('ha_guard_drop', 0.05).value)")
open(dst, 'w').write(t)
print('patched')
