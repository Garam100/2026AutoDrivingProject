p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
t = t.replace("import tf2_ros\n", "import tf2_ros\ntry:\n    from frenet_conversion.square_fit import fit_visible_square  # team library: known-side L-shape fit\nexcept Exception:\n    fit_visible_square = None\n", 1)
t = t.replace("        self.obs_margin = float(p('obs_margin', 0.06).value)",
              "        self.obs_margin = float(p('obs_margin', 0.03).value)\n        self.box_side = float(p('box_side', 0.30).value)")
old = '''        hits, ga = hits[inside], ga[inside]
        if len(hits):
            # boxes are 0.30 m: the unseen part lies behind the visible face
            dirs = np.stack([np.cos(ga), np.sin(ga)], axis=1)
            shadow = [hits + dirs * k for k in (0.1, 0.2, 0.28)]
            pts = np.concatenate([hits] + shadow)
            pts = pts[self.wall_dist(pts) > 0.0]
            self.mem_pts = np.concatenate([self.mem_pts, pts])
            self.mem_t = np.concatenate([self.mem_t, np.full(len(pts), now)])'''
new = '''        hits = hits[inside]
        boxes = [self.box_outline(c, np.array([ox, oy])) for c in self.clusters(hits)]
        boxes = [b for b in boxes if b is not None and len(b)]
        if boxes:
            pts = np.concatenate(boxes)
            self.mem_pts = np.concatenate([self.mem_pts, pts])
            self.mem_t = np.concatenate([self.mem_t, np.full(len(pts), now)])'''
assert old in t
t = t.replace(old, new)
old = '''    # ---------- planning ----------'''
new = '''    @staticmethod
    def clusters(hits):
        """Split consecutive beam hits where neighbours are more than 0.15 m apart."""
        if len(hits) == 0:
            return []
        gaps = np.flatnonzero(np.hypot(*np.diff(hits, axis=0).T) > 0.15) + 1
        return [c for c in np.split(hits, gaps) if len(c) >= 3]

    def box_outline(self, pts, sensor):
        """Outline points of the known-size box that explains a visible cluster."""
        side = self.box_side
        ext = np.ptp(pts, axis=0)
        if np.hypot(*ext) > 1.5 * side * 1.42:       # too large for one box: keep raw points
            return pts
        corners = None
        if fit_visible_square is not None and len(pts) >= 6:
            try:
                fit = fit_visible_square(pts, sensor, side)
                if fit is not None:
                    corners = np.asarray(fit.corners, dtype=float)
            except Exception:
                corners = None
        if corners is None:
            # one visible face: PCA line, box extends away from the sensor;
            # an incompletely seen face is extended to both sides (unknown which)
            c = pts.mean(axis=0)
            u = np.linalg.svd(pts - c)[2][0]
            proj = (pts - c) @ u
            lo, hi = proj.min(), proj.max()
            short = max(0.0, side - (hi - lo))
            lo, hi = lo - short, hi + short
            nrm = np.array([-u[1], u[0]])
            if nrm @ (c - sensor) < 0:
                nrm = -nrm
            a, b = c + u * lo, c + u * hi
            corners = np.array([a, b, b + nrm * side, a + nrm * side])
        out = []
        for k in range(4):
            p0, p1 = corners[k], corners[(k + 1) % 4]
            m = max(2, int(np.hypot(*(p1 - p0)) / 0.03) + 1)
            out.append(p0 + (p1 - p0) * np.linspace(0, 1, m)[:, None])
        return np.concatenate(out)

    # ---------- planning ----------'''
assert old in t
t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
