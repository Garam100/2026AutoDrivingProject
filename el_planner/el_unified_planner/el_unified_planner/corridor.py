"""Obstacle-free corridor along the horizon (Liniger et al. 2015, Sec. on obstacle avoidance).

The corridor is a pair of lateral bounds lower_k <= d_k <= upper_k for every horizon
step. Track bounds give the base corridor; each obstacle removes either the part
left of it or the part right of it. The left/right choice for all obstacles in the
horizon is made jointly with a 1-D dynamic program (Viterbi over the obstacles
sorted by s), so a chicane is handled as a sequence, not obstacle by obstacle.
No rclpy here.
"""
from dataclasses import dataclass
from typing import List, Optional

import numpy as np

LEFT, RIGHT = 0, 1
SIDE_NAME = ('L', 'R')


@dataclass
class Obs:
    s_lo: float      # start of the blocked s-range, relative to the car (already inflated)
    s_hi: float      # end of the blocked s-range, relative to the car (already inflated)
    d_lo: float      # right edge of the obstacle (d_right)
    d_hi: float      # left edge of the obstacle (d_left)
    s_abs: float     # absolute s_center, used to remember decisions between cycles
    d_center: float


@dataclass
class CorridorParams:
    half_width: float = 0.15       # half car width used for clearance [m]
    wall_margin: float = 0.10      # extra clearance to track bounds [m]
    obs_margin: float = 0.08       # extra lateral clearance to obstacles [m]
    w_infeasible: float = 1000.0   # cost per metre of missing corridor width
    w_dev: float = 1.0             # cost per metre of distance from the raceline
    w_swing: float = 2.0           # cost of lateral change per metre of available run-up
    w_switch: float = 200.0        # cost of changing a side chosen earlier: only a side that is
                                   # blocked by > w_switch / w_infeasible (0.2 m) is given up
    commit_dist: float = 1.5       # no side change once the obstacle is this close [m]
    min_runup: float = 0.3         # run-up floor in the swing cost [m]


class SideMemory:
    """Remembers the chosen side per obstacle (matched by position) between cycles."""

    def __init__(self, track_length, match_s=0.6, match_d=0.5, ttl=60):
        self.L = track_length
        self.match_s = match_s
        self.match_d = match_d
        self.ttl = ttl
        self.items = []  # [s_abs, d_center, side, age]
        self.switches = []  # (s_abs, old side, new side) of the last update, for logging

    def lookup(self, o: Obs) -> Optional[int]:
        for it in self.items:
            ds = abs((o.s_abs - it[0] + 0.5 * self.L) % self.L - 0.5 * self.L)
            if ds < self.match_s and abs(o.d_center - it[1]) < self.match_d:
                return it[2]
        return None

    def update(self, obs: List[Obs], sides: List[int]):
        self.switches = []
        for it in self.items:
            it[3] += 1
        for o, sd in zip(obs, sides):
            for it in self.items:
                ds = abs((o.s_abs - it[0] + 0.5 * self.L) % self.L - 0.5 * self.L)
                if ds < self.match_s and abs(o.d_center - it[1]) < self.match_d:
                    if it[2] != sd:
                        self.switches.append((o.s_abs, it[2], sd))
                    it[0], it[1], it[2], it[3] = o.s_abs, o.d_center, sd, 0
                    break
            else:
                self.items.append([o.s_abs, o.d_center, sd, 0])
        self.items = [it for it in self.items if it[3] <= self.ttl]


def _option_bounds(o: Obs, side, mask, lower0, upper0, p: CorridorParams):
    lo = lower0[mask].copy()
    hi = upper0[mask].copy()
    if side == LEFT:
        lo = np.maximum(lo, o.d_hi + p.half_width + p.obs_margin)
    else:
        hi = np.minimum(hi, o.d_lo - p.half_width - p.obs_margin)
    return lo, hi


def build_corridor(rel_s, d_left, d_right, obstacles: List[Obs], cur_d,
                   p: CorridorParams, memory: Optional[SideMemory] = None):
    """Returns lower, upper (arrays over rel_s), chosen sides, tight mask, kept obstacles."""
    upper0 = d_left - (p.half_width + p.wall_margin)
    lower0 = -(d_right - (p.half_width + p.wall_margin))
    # a track narrower than the car: keep the centre of what is left
    bad = lower0 > upper0
    mid = 0.5 * (lower0 + upper0)
    lower0 = np.where(bad, mid, lower0)
    upper0 = np.where(bad, mid, upper0)

    obs = sorted([o for o in obstacles], key=lambda o: o.s_lo)
    masks, opts = [], []
    kept = []
    for o in obs:
        m = (rel_s >= o.s_lo) & (rel_s <= o.s_hi)
        if not np.any(m):
            continue
        kept.append(o)
        masks.append(m)
        per_side = []
        for side in (LEFT, RIGHT):
            lo, hi = _option_bounds(o, side, m, lower0, upper0, p)
            lo_max, hi_min = float(np.max(lo)), float(np.min(hi))
            gap = hi_min - lo_max
            target = float(np.clip(0.0, lo_max, hi_min)) if gap >= 0 else 0.5 * (lo_max + hi_min)
            per_side.append((gap, target, lo_max, hi_min))
        opts.append(per_side)

    n = len(kept)
    sides = []
    if n > 0:
        INF = 1e12
        cost = np.full((n, 2), INF)
        back = np.zeros((n, 2), dtype=int)
        prev = [memory.lookup(o) if memory is not None else None for o in kept]

        def unary(j, sd):
            gap, target, _, _ = opts[j][sd]
            c = p.w_infeasible * max(0.0, -gap) + p.w_dev * abs(target)
            if prev[j] is not None and prev[j] != sd:
                c += p.w_switch
                if kept[j].s_lo < p.commit_dist:
                    c += 0.5 * p.w_infeasible  # committed: switching now means swerving at it
            return c

        for sd in (LEFT, RIGHT):
            runup = max(kept[0].s_lo, p.min_runup)
            cost[0, sd] = unary(0, sd) + p.w_swing * abs(opts[0][sd][1] - cur_d) / runup
        for j in range(1, n):
            for sd in (LEFT, RIGHT):
                best, arg = INF, 0
                for ps in (LEFT, RIGHT):
                    t_prev, t_cur = opts[j - 1][ps][1], opts[j][sd][1]
                    runup = max(kept[j].s_lo - kept[j - 1].s_hi, p.min_runup)
                    c = cost[j - 1, ps] + p.w_swing * abs(t_cur - t_prev) / runup
                    # overlapping blocked ranges: the two choices must leave a common gap
                    if kept[j].s_lo < kept[j - 1].s_hi:
                        common = min(opts[j - 1][ps][3], opts[j][sd][3]) - \
                            max(opts[j - 1][ps][2], opts[j][sd][2])
                        c += p.w_infeasible * max(0.0, -common)
                    if c < best:
                        best, arg = c, ps
                cost[j, sd] = best + unary(j, sd)
                back[j, sd] = arg
        sd = int(np.argmin(cost[n - 1]))
        sides = [0] * n
        for j in range(n - 1, -1, -1):
            sides[j] = sd
            sd = back[j, sd]
        if memory is not None:
            memory.update(kept, sides)

    lower, upper = lower0.copy(), upper0.copy()
    for o, m, sd in zip(kept, masks, sides):
        if sd == LEFT:
            lower[m] = np.maximum(lower[m], o.d_hi + p.half_width + p.obs_margin)
        else:
            upper[m] = np.minimum(upper[m], o.d_lo - p.half_width - p.obs_margin)
    # Never return an empty corridor: where it closes, aim at the middle of the gap.
    tight = lower > upper
    mid = 0.5 * (lower + upper)
    lower = np.where(tight, mid, lower)
    upper = np.where(tight, mid, upper)
    return lower, upper, sides, tight, kept
