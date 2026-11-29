p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
# 1) memory keeps raw wall-filtered hits; outlines are rebuilt from all remembered hits each tick
old = '''        hits = hits[inside]
        boxes = [self.box_outline(c, np.array([ox, oy])) for c in self.clusters(hits)]
        boxes = [b for b in boxes if b is not None and len(b)]
        if boxes:
            pts = np.concatenate(boxes)
            self.mem_pts = np.concatenate([self.mem_pts, pts])
            self.mem_t = np.concatenate([self.mem_t, np.full(len(pts), now)])'''
new = '''        hits = hits[inside]
        self.sensor = np.array([ox, oy])
        if len(hits):
            self.mem_pts = np.concatenate([self.mem_pts, hits])
            self.mem_t = np.concatenate([self.mem_t, np.full(len(hits), now)])'''
assert old in t; t = t.replace(old, new)
# voxel 3 cm instead of 4 cm
t = t.replace("key = np.round(self.mem_pts / 0.04).astype(np.int64)", "key = np.round(self.mem_pts / 0.03).astype(np.int64)")
old = '''    @staticmethod
    def clusters(hits):
        """Split consecutive beam hits where neighbours are more than 0.15 m apart."""
        if len(hits) == 0:
            return []
        gaps = np.flatnonzero(np.hypot(*np.diff(hits, axis=0).T) > 0.15) + 1
        return [c for c in np.split(hits, gaps) if len(c) >= 3]
'''
new = '''    def obstacle_outlines(self):
        """Cluster remembered hits (0.12 m linkage) and fit one known-size box per cluster."""
        pts = self.mem_pts
        if len(pts) < 3:
            self.obs_pts = np.zeros((0, 2)); return
        from scipy.sparse.csgraph import connected_components
        tree = cKDTree(pts)
        graph = tree.sparse_distance_matrix(tree, 0.12, output_type='coo_matrix')
        ncomp, lab = connected_components(graph, directed=False)
        sensor = getattr(self, 'sensor', pts.mean(axis=0))
        out = []
        for c in range(ncomp):
            cp = pts[lab == c]
            if len(cp) < 3:
                continue
            o = self.box_outline(cp, sensor)
            if o is not None and len(o):
                out.append(o)
        self.obs_pts = np.concatenate(out) if out else np.zeros((0, 2))
'''
assert old in t; t = t.replace(old, new)
# one-face case: only a small extension along the face
old = '''            short = max(0.0, side - (hi - lo))
            lo, hi = lo - short, hi + short'''
new = '''            short = min(0.06, max(0.0, side - (hi - lo)) / 2)
            lo, hi = lo - short, hi + short'''
assert old in t; t = t.replace(old, new)
# planner uses the outlines
old = '''        win = np.zeros(0, dtype=bool)
        if len(self.mem_pts):
            ms, md, _ = self.frenet(self.mem_pts)
            rel = (ms - s0 + self.L / 2) % self.L - self.L / 2
            win = (rel > -1.0) & (rel < H + 1.0)'''
new = '''        win = np.zeros(0, dtype=bool)
        obs = getattr(self, 'obs_pts', np.zeros((0, 2)))
        if len(obs):
            ms, md, _ = self.frenet(obs)
            rel = (ms - s0 + self.L / 2) % self.L - self.L / 2
            win = (rel > -1.0) & (rel < H + 1.0)'''
assert old in t; t = t.replace(old, new)
t = t.replace("            otree = cKDTree(self.mem_pts[win])", "            otree = cKDTree(obs[win])")
old = '''        self.update_obstacles(now)
'''
new = '''        self.update_obstacles(now)
        self.obstacle_outlines()
'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
