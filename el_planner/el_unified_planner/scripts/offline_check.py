#!/usr/bin/env python3
"""Offline check of the planner core on a map's raceline, without ROS running.

Drives a point along the planned paths (the car is assumed to follow the plan exactly),
with random static obstacles, and reports solve time, failures and the minimum
clearance between the path and every obstacle / track bound.

usage: python3 scripts/offline_check.py <global_waypoints.json> [num_obstacles] [seed] [laps]
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from el_unified_planner.planner_core import PlannerCore, PlannerParams, RawObstacle  # noqa: E402
from el_unified_planner.track import RefTrack  # noqa: E402


def main():
    path = sys.argv[1]
    n_obs = int(sys.argv[2]) if len(sys.argv) > 2 else 3
    seed = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    laps = int(sys.argv[4]) if len(sys.argv) > 4 else 2
    w = json.load(open(path))['global_traj_wpnts_iqp']['wpnts']
    tr = RefTrack([p['s_m'] for p in w], [p['x_m'] for p in w], [p['y_m'] for p in w],
                  [p['d_left'] for p in w], [p['d_right'] for p in w])
    tr.set_speed([p['s_m'] for p in w], [0.5 * p['vx_mps'] for p in w])
    P = PlannerParams()
    core = PlannerCore(tr, P)
    rng = np.random.default_rng(seed)
    size, half_car = 0.30, 0.10  # sim body half width (0.2032 m)

    def draw():
        obs = []
        for s in rng.uniform(3.0, tr.length - 1.0, n_obs):
            dl, dr = tr.d_left(s), tr.d_right(s)
            d = rng.uniform(-dr + 0.15 + size / 2, dl - 0.15 - size / 2)
            obs.append(RawObstacle(s - size / 2, s + size / 2, s, d + size / 2, d - size / 2,
                                   d, size))
        return obs

    s, d, yaw = 0.0, 0.0, float(tr.psi(0.0))
    times, fails, min_obs, min_wall = [], 0, 9.0, 9.0
    free_dev, uturn_d = [], []
    obs = draw()
    dt = 0.05
    lap = 0
    while lap < laps:
        visible = [o for o in obs if 0 < tr.rel_s(o.s_center, s) < 7.0 or
                   abs(tr.rel_s(o.s_center, s)) < 0.5]
        out = core.plan(s, d, yaw, visible)
        times.append(out['solve_ms'])
        if not out['obstacles']:
            free_dev.append(float(np.max(np.abs(out['d']))))
        if 6.0 <= s <= 10.0:
            uturn_d.append(d)
        if not out['ok']:
            fails += 1
            print(f'  fail at s={s:.2f} d={d:.3f}: {out["status"]}, '
                  f'obstacles {len(out["obstacles"])}, sides {out["sides"]}')
        # advance along the plan by v*dt
        step = max(out['v'][0], 0.5) * dt
        i = min(int(round(step / P.out_step)), len(out['x']) - 2)
        frac = step / P.out_step - i if step / P.out_step > i else 0.0
        s_new = out['s'][i] + frac * ((out['s'][i + 1] - out['s'][i]) % tr.length)
        d = float(out['d'][i] + frac * (out['d'][i + 1] - out['d'][i]))
        yaw = float(out['psi'][i])
        if s_new < s - 1.0:
            lap += 1
            obs = draw()  # race_manager redraws obstacles every lap
        s = float(s_new % tr.length)
        for o in obs:
            if abs(tr.rel_s(o.s_center, s)) < size / 2 + 0.29:
                gap = max(o.d_right - d, d - o.d_left) - half_car
                min_obs = min(min_obs, gap)
        min_wall = min(min_wall, tr.d_left(s) - d - half_car, tr.d_right(s) + d - half_car)
    t = np.array(times)
    print(f'cycles {len(t)}, solve mean {t.mean():.1f} ms, p95 {np.percentile(t, 95):.1f} ms, '
          f'max {t.max():.1f} ms, MPC failures {fails}')
    print(f'min lateral clearance: obstacle {min_obs:.3f} m, wall {min_wall:.3f} m '
          f'(negative = overlap)')
    if free_dev:
        fd = np.array(free_dev)
        print(f'no-obstacle cycles {len(fd)}: plan |d| from raceline median {np.median(fd):.3f} m, '
              f'max {fd.max():.3f} m')
    if uturn_d:
        print(f'bottom U-turn (s 6-10): d range [{min(uturn_d):.3f}, {max(uturn_d):.3f}] m '
              f'(right/inner wall at d = -0.46)')


if __name__ == '__main__':
    main()
