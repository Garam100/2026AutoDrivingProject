#!/usr/bin/env python3
"""Offline drivability check: can a forward-only car (sim steering limit, sim collision box) get past
an obstacle set?  feas.py ID[,ID...] --s0 S0 --s1 S1 [--d0 D] [--psi0 dpsi] [--png out.png]
Uses the race_manager candidate pool so IDs match the spawner log (s{idx}d{d}t{t})."""
import argparse, heapq, json, math, os, sys, time
import numpy as np, yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree
from race_manager.placement import generate_candidates
from race_manager.track import Track

MAPD = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin'
WB, MAXST = 0.3302, 0.4189
OFFS = np.array([0.0, 0.1, 0.2, 0.3]); R = math.hypot(0.05, 0.155)

ap = argparse.ArgumentParser()
ap.add_argument('ids'); ap.add_argument('--s0', type=float, default=15.0); ap.add_argument('--s1', type=float, default=29.0)
ap.add_argument('--d0', type=float, default=0.0); ap.add_argument('--psi0', type=float, default=0.0)
ap.add_argument('--x0', type=float); ap.add_argument('--y0', type=float); ap.add_argument('--th0', type=float)
ap.add_argument('--margin', type=float, default=0.0); ap.add_argument('--png'); ap.add_argument('--maxn', type=int, default=400000)
ap.add_argument('--fast', action='store_true'); ap.add_argument('--budget', type=float, default=0.4)
a = ap.parse_args()

wp = os.path.join(MAPD, 'global_waypoints.json')
tr = Track(wp)
cfg = yaml.safe_load(open('/home/misys/forza_ws/race_stack/install/race_manager/share/race_manager/config/race_manager_params.yaml'))['obstacle_spawner']['ros__parameters']
cands = generate_candidates(tr, size=cfg['obstacle_size'], wall_margin=cfg['wall_margin'], car_width=cfg['car_width'],
                            squeeze_clearance=cfg['squeeze_clearance'], spacing=cfg['candidate_spacing'],
                            d_step=cfg['candidate_d_step'], thetas=list(cfg['candidate_thetas']),
                            exclusion_ahead=cfg['exclusion_ahead'], exclusion_behind=cfg['exclusion_behind'],
                            min_severity=cfg['min_severity'])
byid = {c.id: c for c in cands}
boxes = [byid[i] for i in a.ids.split(',') if i]
sz = cfg['obstacle_size']
opts = []
for b in boxes:
    u = np.linspace(-sz / 2, sz / 2, 16)
    loc = np.concatenate([np.stack([u, np.full_like(u, s)], 1) for s in (-sz / 2, sz / 2)] +
                         [np.stack([np.full_like(u, s), u], 1) for s in (-sz / 2, sz / 2)])
    c, s_ = math.cos(b.theta), math.sin(b.theta)
    opts.append(np.stack([b.x + c * loc[:, 0] - s_ * loc[:, 1], b.y + s_ * loc[:, 0] + c * loc[:, 1]], 1))
    print(f'{b.id}: s {b.s:.2f} d {b.d:+.2f} side {b.side} x {b.x:.2f} y {b.y:.2f}')
otree = cKDTree(np.concatenate(opts)) if opts else None

ym = [f for f in os.listdir(MAPD) if f.endswith('.yaml') and 'speed' not in f][0]
meta = yaml.safe_load(open(os.path.join(MAPD, ym)))
img = np.array(Image.open(os.path.join(MAPD, meta['image'])).convert('L'))
res = meta['resolution']; ox, oy = meta['origin'][:2]; H, W = img.shape
occ = img < 128
edt = distance_transform_edt(~occ) * res

def wd(p):
    c = np.clip(((p[:, 0] - ox) / res).astype(int), 0, W - 1); r = np.clip(H - 1 - ((p[:, 1] - oy) / res).astype(int), 0, H - 1)
    return edt[r, c]

X = np.array([[w['x_m'], w['y_m'], w['s_m'], w['psi_rad']] for w in json.load(open(wp))['global_traj_wpnts_iqp']['wpnts']])
L = X[-1, 2]
wtree = cKDTree(X[:, :2])

def sof(px, py):
    i = wtree.query([px, py])[1]; return X[i, 2], i

def free(px, py, th, m=a.margin):
    p = np.stack([px + OFFS * math.cos(th), py + OFFS * math.sin(th)], 1)
    if np.any(wd(p) - R < m): return False
    if otree is not None and np.any(otree.query(p)[0] - R < m): return False
    return True

if a.x0 is not None:
    x0, y0, th0 = a.x0, a.y0, a.th0
else:
    i0 = int(np.argmin(np.abs(X[:, 2] - a.s0)))
    x0 = X[i0, 0] - math.sin(X[i0, 3]) * a.d0; y0 = X[i0, 1] + math.cos(X[i0, 3]) * a.d0; th0 = X[i0, 3] + a.psi0
s_start = sof(x0, y0)[0]
print(f'start ({x0:.2f},{y0:.2f},{th0:.2f}) s {s_start:.2f} free {free(x0, y0, th0)}')

if a.fast:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from hafast import hybrid_astar
    obs = np.concatenate(opts) if opts else np.zeros((0, 2))
    s_of = lambda xy: X[wtree.query(xy)[1], 2]
    psi_of = lambda s: X[int(np.argmin(np.abs(X[:, 2] - s))), 3]
    for gp in (3.0, 3.5, 4.5):
        for mg in (0.0, 0.02, 0.03):
            p, info = hybrid_astar(x0, y0, th0, wd, obs, s_of, psi_of, L, OFFS, R, goal_prog=gp, margin=mg, budget=a.budget)
            print(f'fast goal {gp} margin {mg}: {"found %d pts" % len(p) if p is not None else "none"} {info}')
    sys.exit(0)

def prog(px, py):
    s, _ = sof(px, py); ds = (s - s_start) % L
    return ds if ds < L / 2 else 0.0
goal = (a.s1 - s_start) % L
step, rxy, rth = 0.1, 0.05, math.radians(5)
steers = np.linspace(-MAXST, MAXST, 11)
key = lambda px, py, t: (int(round(px / rxy)), int(round(py / rxy)), int(round(t / rth)) % 72)
openq = [(goal, 0.0, (x0, y0, th0), None)]; par = {}; seen = set(); n = 0; t0 = time.time(); best = (0, None)
found = None
while openq and n < a.maxn:
    f, g, nd, pk = heapq.heappop(openq); k = key(*nd)
    if k in seen: continue
    seen.add(k); par[k] = (nd, pk); n += 1
    pr = prog(nd[0], nd[1])
    if pr > best[0]: best = (pr, k)
    if pr >= goal: found = k; break
    for st in steers:
        nth = nd[2] + step * math.tan(st) / WB
        nx = nd[0] + step * math.cos(nth); ny = nd[1] + step * math.sin(nth)
        if key(nx, ny, nth) in seen or not free(nx, ny, nth): continue
        ng = g + step
        heapq.heappush(openq, (ng + 1.0 * (goal - prog(nx, ny)), ng, (nx, ny, nth), k))
print(f'{"FEASIBLE" if found else "INFEASIBLE"} expanded {n} in {time.time() - t0:.1f}s; best progress {best[0]:.2f}/{goal:.2f} m')
kk = found or best[1]; path = []
while kk is not None:
    nd, kk = par[kk]; path.append(nd)
path = np.array(path[::-1])
if a.png:
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 8))
    ext = [ox, ox + W * res, oy, oy + H * res]
    ax.imshow(occ, cmap='gray_r', extent=ext, origin='upper')
    for o in opts: ax.plot(o[:, 0], o[:, 1], 'r.', ms=2)
    ax.plot(X[:, 0], X[:, 1], 'b-', lw=0.5)
    ax.plot(path[:, 0], path[:, 1], 'g-' if found else 'm-')
    for p in path[::5]:
        c, s_ = math.cos(p[2]), math.sin(p[2])
        box = np.array([[0.105, -0.155], [0.435, -0.155], [0.435, 0.155], [0.105, 0.155], [0.105, -0.155]])
        ax.plot(p[0] + c * box[:, 0] - s_ * box[:, 1], p[1] + s_ * box[:, 0] + c * box[:, 1], 'g-', lw=0.3)
    m = np.concatenate([path[:, :2]] + opts)
    ax.set_xlim(m[:, 0].min() - 1.5, m[:, 0].max() + 1.5); ax.set_ylim(m[:, 1].min() - 1.5, m[:, 1].max() + 1.5)
    ax.set_aspect('equal'); fig.savefig(a.png, dpi=110)
