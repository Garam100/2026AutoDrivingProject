"""One planning cycle: corridor -> path MPC -> local path in map frame + speed profile.

Kept free of rclpy so it can be run offline (see scripts/offline_check.py).
"""
import time
from dataclasses import dataclass, field

import numpy as np
from scipy.interpolate import CubicHermiteSpline

from el_unified_planner.corridor import CorridorParams, Obs, SideMemory, build_corridor
from el_unified_planner.mpc import MpcParams, PathMPC
from el_unified_planner.track import RefTrack, wrap_angle


@dataclass
class PlannerParams:
    out_step: float = 0.1          # spacing of /local_waypoints (PP/MAP assume 0.1 m)
    front_margin: float = 0.8      # blocked range starts this far before the obstacle [m]
    rear_margin: float = 1.0       # and ends this far after it [m]
    v_avoid: float = 2.5           # speed cap inside a blocked range [m/s]
    a_lat_max: float = 6.0         # lateral acceleration limit for the path speed [m/s^2]
    a_brake: float = 5.0           # deceleration used in the backward speed pass [m/s^2]
    v_min: float = 1.0             # speed floor: the planner never asks the car to stop [m/s]
    v_tight: float = 2.0           # speed cap where the corridor is (almost) closed [m/s]
    tight_width: float = 0.06      # corridor width below which a step counts as tight [m]
    mpc: MpcParams = field(default_factory=MpcParams)
    corridor: CorridorParams = field(default_factory=CorridorParams)


@dataclass
class RawObstacle:
    s_start: float
    s_end: float
    s_center: float
    d_left: float
    d_right: float
    d_center: float
    size: float


class PlannerCore:
    def __init__(self, track: RefTrack, p: PlannerParams):
        self.track = track
        self.p = p
        self.mpc = PathMPC(p.mpc)
        self.memory = SideMemory(track.length)
        self.last = None   # (s0, u) of the previous solution
        self.n_fail = 0

    def _to_obs(self, ro: RawObstacle, s0, horizon):
        tr, L = self.track, self.track.length
        c = float(tr.rel_s(ro.s_center, s0))
        half_s = max(((ro.s_end - ro.s_start) % L) / 2.0, ro.size / 2.0)
        s_lo = c - half_s - self.p.front_margin
        s_hi = c + half_s + self.p.rear_margin
        if s_hi < -0.1 or s_lo > horizon:
            return None
        d_lo = min(ro.d_right, ro.d_center - ro.size / 2.0)
        d_hi = max(ro.d_left, ro.d_center + ro.size / 2.0)
        # clusters that lie outside the track (wall pieces) do not constrain anything
        if d_lo > tr.d_left(ro.s_center) + 0.1 or d_hi < -tr.d_right(ro.s_center) - 0.1:
            return None
        return Obs(s_lo=s_lo, s_hi=s_hi, d_lo=d_lo, d_hi=d_hi,
                   s_abs=ro.s_center, d_center=ro.d_center)

    def plan(self, s0, d0, yaw, raw_obstacles):
        t0 = time.perf_counter()
        p, tr = self.p, self.track
        N, ds = p.mpc.N, p.mpc.ds
        horizon = N * ds
        rel = np.arange(N + 1) * ds
        s_abs = s0 + rel
        kr = tr.kappa(s_abs)
        dl, dr = tr.d_left(s_abs), tr.d_right(s_abs)

        obs = [o for o in (self._to_obs(ro, s0, horizon) for ro in raw_obstacles) if o is not None]
        lower, upper, sides, tight, kept = build_corridor(
            rel, dl, dr, obs, d0, p.corridor, self.memory)

        e0 = float(wrap_angle(yaw - tr.psi(s0)))
        e0 = float(np.clip(e0, -1.0, 1.0))
        if self.last is not None:
            shift = float(tr.rel_s(s0, self.last[0]))
            u_prev = float(np.interp(shift, np.arange(N) * ds, self.last[1]))
        else:
            u_prev = float(kr[0])

        sol = self.mpc.solve(d0, e0, kr, lower, upper, u_prev)
        if sol is not None:
            d, e, u, sl = sol
            self.last = (s0, u)
            self.n_fail = 0
            ok = True
        else:
            # fallback: move linearly into the corridor over 2 m, never leave it afterwards
            self.n_fail += 1
            target = np.clip(0.0, lower, upper)
            blend = np.clip(rel / 2.0, 0.0, 1.0)
            d = np.clip(d0 + (target - d0) * blend, lower, upper)
            d[0] = d0
            e = np.gradient(d, ds)
            sl = np.zeros_like(d)
            self.last = None
            ok = False

        out = self._make_path(s0, rel, d, e, kr, lower, upper, tight, sl, kept)
        out['ok'] = ok
        out['status'] = self.mpc.last_status
        out['solve_ms'] = (time.perf_counter() - t0) * 1000.0
        out['sides'] = sides
        out['obstacles'] = kept
        out['corridor'] = (s_abs, lower, upper)
        return out

    def _make_path(self, s0, rel, d, e, kr, lower, upper, tight, sl, kept):
        p, tr = self.p, self.track
        # smooth d(s) using the heading error as slope (d' = (1 - kr d) tan e)
        slope = (1.0 - kr * d) * np.tan(np.clip(e, -1.2, 1.2))
        spl = CubicHermiteSpline(rel, d, slope)
        rel_f = np.arange(0.0, rel[-1] + 1e-9, 0.025)
        d_f = spl(rel_f)
        s_f = s0 + rel_f
        x_f, y_f = tr.to_cartesian(s_f, d_f)
        seg = np.hypot(np.diff(x_f), np.diff(y_f))
        arc = np.concatenate([[0.0], np.cumsum(seg)])

        arc_o = np.arange(0.0, arc[-1], p.out_step)
        x = np.interp(arc_o, arc, x_f)
        y = np.interp(arc_o, arc, y_f)
        s_o = np.interp(arc_o, arc, s_f)
        d_o = np.interp(arc_o, arc, d_f)
        psi = np.arctan2(np.gradient(y), np.gradient(x))
        kappa = np.gradient(np.unwrap(psi)) / p.out_step
        kappa = np.convolve(np.pad(kappa, 2, mode='edge'), np.ones(5) / 5.0, mode='valid')

        # speed profile
        v = tr.speed(s_o)
        v = np.minimum(v, np.sqrt(p.a_lat_max / np.maximum(np.abs(kappa), 1e-3)))
        rel_o = s_o - s0
        width = upper - lower
        is_tight = (tight | (sl > 0.02) | (width < p.tight_width)).astype(float)
        tight_o = np.interp(rel_o, rel, is_tight) > 0.0
        v = np.where(tight_o, np.minimum(v, p.v_tight), v)
        # slower next to an obstacle: shorter controller lookahead, less corner cutting
        for o in kept:
            beside = (rel_o >= o.s_lo) & (rel_o <= o.s_hi)
            v = np.where(beside, np.minimum(v, p.v_avoid), v)
        for i in range(len(v) - 2, -1, -1):
            v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2.0 * p.a_brake * p.out_step))
        v = np.maximum(v, p.v_min)

        s_mod = np.mod(s_o, tr.length)
        return {
            'x': x, 'y': y, 's': s_mod, 'd': d_o, 'psi': psi, 'kappa': kappa, 'v': v,
            'd_left': tr.d_left(s_mod) - d_o, 'd_right': tr.d_right(s_mod) + d_o,
            'max_slack': float(np.max(sl)),
        }
