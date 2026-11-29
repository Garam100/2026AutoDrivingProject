p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = """        c = np.stack([cx, cy], 1)
        if np.any(self.wall_dist(c) - CIRCLE_R < margin):
            return False
        obs = self.obs_outside_body(x, y, yaw)
        if len(obs):
            d, _ = cKDTree(obs).query(c)
            if np.any(d - CIRCLE_R < margin):
                return False
        return True"""
new = """        c = np.stack([cx, cy], 1)
        c0 = np.stack([x + CIRCLE_OFFS * math.cos(yaw), y + CIRCLE_OFFS * math.sin(yaw)], 1)
        # a car already this close may keep its distance, but must not get closer (same rule as the planner)
        w_now = float(np.min(self.wall_dist(c0))) - CIRCLE_R
        if np.any(self.wall_dist(c) - CIRCLE_R < min(margin, w_now - 0.005)):
            return False
        obs = self.obs_outside_body(x, y, yaw)
        if len(obs):
            tree = cKDTree(obs)
            o_now = float(np.min(tree.query(c0)[0])) - CIRCLE_R
            d, _ = tree.query(c)
            if np.any(d - CIRCLE_R < min(margin, o_now - 0.005)):
                return False
        return True"""
assert t.count(old) == 1
t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
