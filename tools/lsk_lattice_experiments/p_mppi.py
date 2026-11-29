"""p_mppi.py SRC DST : MPPI tracking controller (sampling-based contouring control) in place of pure pursuit
for normal driving. The lattice planner still picks the path (which side of the boxes) and the safe speed
caps; MPPI rolls the simulator's car model forward and picks steering and speed that make progress along
that path within the lateral-acceleration limit, instead of the conservative path-curvature speed limit.
Pure pursuit stays for low speed, escape and Hybrid A* recovery, and is always one of the MPPI samples."""
import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()


def rep(old, new):
    global t
    assert t.count(old) == 1, old[:70]
    t = t.replace(old, new)


# parameters
rep("""        self.start_delay = float(p('start_delay', 10.0).value)""",
    """        self.start_delay = float(p('start_delay', 10.0).value)
        self.mppi = bool(p('mppi', True).value)
        self.mppi_k = int(p('mppi_k', 128).value)            # samples
        self.mppi_t = int(p('mppi_t', 12).value)             # steps of 0.05 s
        self.mppi_alat = float(p('mppi_alat', 9.5).value)    # lateral acceleration limit in the rollouts
        self.mppi_vmin = float(p('mppi_vmin', 1.5).value)
        self._rng = np.random.default_rng(0)""")

# speed caps for MPPI: raceline profile with braking and the scalar caps, but no path-curvature limit
rep("""        # pure pursuit
        Ld = max(self.la_min, min(2.4, self.la_min + self.la_gain * v))""",
    """        use_mppi = (self.mppi and found and not self.escape and getattr(self, 'ha_path', None) is None
                    and self.tight_k >= 0.0 and v > self.mppi_vmin and clear >= 0.12)
        if use_mppi:
            vr = self.VX[idx] * self.speed_scale
            for j in range(len(vr) - 2, -1, -1):
                vr[j] = min(vr[j], math.sqrt(vr[j + 1] ** 2 + 2 * self.a_brake * 0.2))
            # shortcut: the scalar caps (visibility, slowed plan, tight gap) hold over the whole horizon
            vr = np.minimum(vr, min(lims['vis'], lims['vcap'], lims['tight']))
        # pure pursuit
        Ld = max(self.la_min, min(2.4, self.la_min + self.la_gain * v))""")
rep("""        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        if self.trace_file:""",
    """        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        if use_mppi:
            steer, speed, used = self.mppi_control(x, y, yaw, v, path, vr, steer, speed)
            if used:
                self.lim_name = 'mppi'
        else:
            self._mppi_nom = None
        self._steer_cmd = steer
        if self.trace_file:""")

# the controller itself
rep("""    def report(self):""",
    """    def mppi_rollout(self, x, y, yaw, v, U):
        \"\"\"Kinematic bicycle with the simulator's actuators: steering rate 3.2 rad/s, speed loop
        4.755*dv accelerating / 19.02*dv braking, clipped at 9.51 m/s^2. U: (K, T, 2) steer, speed.\"\"\"
        K, T, dt = U.shape[0], U.shape[1], 0.05
        px = np.full(K, x); py = np.full(K, y); ps = np.full(K, yaw); vv = np.full(K, max(v, 0.0))
        d = np.full(K, getattr(self, '_steer_cmd', 0.0))
        X = np.empty((K, T)); Y = np.empty((K, T)); P = np.empty((K, T)); V = np.empty((K, T)); D = np.empty((K, T))
        for k in range(T):
            d = d + np.clip(U[:, k, 0] - d, -3.2 * dt, 3.2 * dt)
            dv = U[:, k, 1] - vv
            a = np.clip(np.where(dv > 0, 4.755 * dv, 19.02 * dv), -9.51, 9.51)
            vv = np.maximum(vv + a * dt, 0.0)
            ps = ps + vv * np.tan(d) / WHEELBASE * dt
            px = px + vv * np.cos(ps) * dt; py = py + vv * np.sin(ps) * dt
            X[:, k], Y[:, k], P[:, k], V[:, k], D[:, k] = px, py, ps, vv, d
        return X, Y, P, V, D

    def mppi_cost(self, U, X, Y, P, V, D, path, vr, otree, v):
        K, T = X.shape
        dx = X[:, :, None] - path[None, None, :, 0]; dy = Y[:, :, None] - path[None, None, :, 1]
        d2 = dx * dx + dy * dy
        jn = np.argmin(d2, axis=2); dmin2 = np.take_along_axis(d2, jn[:, :, None], axis=2)[:, :, 0]
        over = np.maximum(V - vr[jn], 0.0)
        # commanded steering: the slow steering servo must not be used to hide an over-the-limit command
        alat = V * V * np.abs(np.tan(np.maximum(np.abs(U[:, :, 0]), np.abs(D)))) / WHEELBASE
        cx = X[:, :, None] + CIRCLE_OFFS[None, None, :] * np.cos(P)[:, :, None]
        cy = Y[:, :, None] + CIRCLE_OFFS[None, None, :] * np.sin(P)[:, :, None]
        pts = np.stack([cx.ravel(), cy.ravel()], 1)
        clr = self.wall_dist(pts) - CIRCLE_R - (self.wall_margin + self.margin_gain_wall * v)
        if otree is not None:
            od, _ = otree.query(pts, distance_upper_bound=1.0)
            clr = np.minimum(clr, np.minimum(od, 1.0) - CIRCLE_R - (self.obs_margin + self.margin_gain_obs * v))
        clr = clr.reshape(K, T, len(CIRCLE_OFFS)).min(axis=2)
        dmin = np.sqrt(dmin2)
        cost = (30.0 * dmin2.sum(1) + 200.0 * (np.maximum(dmin - 0.25, 0.0) ** 2).sum(1) + 20.0 * (over ** 2).sum(1)
                + 2.0 * (np.maximum(alat - self.mppi_alat, 0.0) ** 2).sum(1)
                + 1000.0 * (clr < 0.0).sum(1)
                + 0.5 * (np.diff(U[:, :, 0], axis=1) ** 2).sum(1)
                + 2.0 * (U[:, 0, 0] - getattr(self, '_steer_cmd', 0.0)) ** 2
                - 5.0 * jn[:, -1] * 0.2)                       # progress along the path (contouring)
        return cost, clr.min(axis=1)

    def mppi_control(self, x, y, yaw, v, path, vr, steer_pp, speed_pp):
        \"\"\"Returns (steer, speed, used). Pure pursuit is sample 1; any colliding answer falls back.\"\"\"
        K, T = self.mppi_k, self.mppi_t
        # only the stretch of path the rollouts can reach (0.05 s steps at up to the cap speed, +1 m)
        nreach = int(math.ceil((max(v, float(vr.max())) * 0.05 * T + 1.0) / 0.2)) + 1
        path, vr = path[:nreach], vr[:nreach]
        nom = getattr(self, '_mppi_nom', None)
        if nom is None or nom.shape[0] != T:
            nom = np.tile([steer_pp, speed_pp], (T, 1))
        else:
            nom = np.vstack([nom[1:], nom[-1:]])
        U = nom[None, :, :] + self._rng.normal(0.0, 1.0, (K, T, 2)) * np.array([0.08, 1.0])
        U[0] = nom
        U[1, :, 0] = steer_pp; U[1, :, 1] = speed_pp
        # fixed seeds: random samples rarely reach "slow down and turn" from the warm start
        seeds = [(g * steer_pp, f * float(vr[0])) for g in (0.6, 1.0, 1.3) for f in (0.5, 0.7, 0.85, 1.0)]
        for q, (sg, sv) in enumerate(seeds):
            U[2 + q, :, 0] = sg; U[2 + q, :, 1] = sv
        U[:, :, 0] = np.clip(U[:, :, 0], -MAX_STEER, MAX_STEER)
        U[:, :, 1] = np.clip(U[:, :, 1], 0.0, float(vr.max()) + 0.5)
        obs = getattr(self, 'obs_pts', np.zeros((0, 2)))
        otree = cKDTree(obs) if len(obs) else None
        X, Y, P, V, D = self.mppi_rollout(x, y, yaw, v, U)
        cost, cmin = self.mppi_cost(U, X, Y, P, V, D, path, vr, otree, v)
        wts = np.exp(-(cost - cost.min()) / 0.5); wts /= wts.sum()
        new = (wts[:, None, None] * U).sum(axis=0)
        # check the averaged sequence itself; an average of safe samples can still clip a box
        Xn, Yn, Pn, Vn, Dn = self.mppi_rollout(x, y, yaw, v, new[None])
        _, cn = self.mppi_cost(new[None], Xn, Yn, Pn, Vn, Dn, path, vr, otree, v)
        if cn[0] < 0.0:
            b = int(np.argmin(cost))
            if cmin[b] < 0.0:
                self._mppi_nom = None
                self.stats['mppi_fallback'] = self.stats.get('mppi_fallback', 0) + 1
                return steer_pp, speed_pp, False
            new = U[b].copy()
        self._mppi_nom = new
        steer = float(np.clip(new[0, 0], -MAX_STEER, MAX_STEER))
        speed = float(min(new[0, 1], vr[0]))
        return steer, speed, True

    def report(self):""")
open(dst, 'w').write(t)
print('patched')
