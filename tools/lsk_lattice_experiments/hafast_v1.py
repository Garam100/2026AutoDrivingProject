"""Fast forward-only Hybrid A* on a local clearance grid (shared by lattice_pp.py and offline tests).

Collision: a local distance grid = min(map wall distance, distance to obstacle points), built once per
search with scipy's EDT, so a footprint check is 4 array look-ups.  Goal: progress along the raceline
(arc length) of at least `goal_prog` m with heading within 0.6 rad of the raceline -- not a point on the
raceline, which may itself be blocked.  After the PythonRobotics HybridAStar idea (A. Sakai)."""
import heapq, math, time
import numpy as np
from scipy.ndimage import distance_transform_edt

WB, MAXST = 0.3302, 0.4189


def hybrid_astar(x, y, yaw, wall_dist_fn, obs, s_of, psi_of, L, offs, rad, goal_prog=3.5, margin=0.02,
                 budget=0.4, half=4.5, cell=0.05, step=0.2, res_xy=0.1, res_th=math.radians(7.5), w=2.0):
    """Returns (path Nx3 or None, info). s_of(xy Nx2) -> s array; psi_of(s array) -> raceline heading."""
    t0 = time.perf_counter()
    n = int(2 * half / cell)
    gx0, gy0 = x - half, y - half
    cx = gx0 + (np.arange(n) + 0.5) * cell
    GX, GY = np.meshgrid(cx, cx)                       # [row=y, col=x]
    wall = wall_dist_fn(np.stack([GX.ravel(), GY.ravel()], 1)).reshape(n, n)
    clear = wall
    if len(obs):
        occ = np.zeros((n, n), bool)
        oc = ((obs[:, 0] - gx0) / cell).astype(int); orr = ((obs[:, 1] - gy0) / cell).astype(int)
        ok = (oc >= 0) & (oc < n) & (orr >= 0) & (orr < n)
        occ[orr[ok], oc[ok]] = True
        if occ.any():
            clear = np.minimum(wall, distance_transform_edt(~occ) * cell)
    need = rad + margin
    co, si = np.cos, np.sin

    def free(px, py, th):
        c = ((px + offs * co(th) - gx0) / cell).astype(int); r = ((py + offs * si(th) - gy0) / cell).astype(int)
        if c.min() < 0 or r.min() < 0 or c.max() >= n or r.max() >= n:
            return False
        return bool(np.all(clear[r, c] >= need))

    s0 = float(s_of(np.array([[x, y]]))[0])

    def prog(px, py):
        d = (float(s_of(np.array([[px, py]]))[0]) - s0) % L
        return d if d < L / 2 else 0.0

    nth_bins = int(round(2 * math.pi / res_th))
    key = lambda px, py, t: (int(round(px / res_xy)), int(round(py / res_xy)), int(round(t / res_th)) % nth_bins)
    steers = (-MAXST, -0.28, -0.14, 0.0, 0.14, 0.28, MAXST)
    openq = [(w * goal_prog, 0.0, (x, y, yaw), None)]
    par, seen, cnt = {}, set(), 0
    found = None
    while openq and time.perf_counter() - t0 < budget:
        f, g, nd, pk = heapq.heappop(openq)
        k = key(*nd)
        if k in seen:
            continue
        seen.add(k); par[k] = (nd, pk); cnt += 1
        pr = prog(nd[0], nd[1])
        if pr >= goal_prog:
            sg = (s0 + pr) % L
            dpsi = abs(math.atan2(math.sin(nd[2] - psi_of(sg)), math.cos(nd[2] - psi_of(sg))))
            if dpsi < 0.6:
                found = k; break
        for st in steers:
            nth = nd[2] + step * math.tan(st) / WB
            mth = nd[2] + 0.5 * step * math.tan(st) / WB
            nx = nd[0] + step * math.cos(mth); ny = nd[1] + step * math.sin(mth)
            if key(nx, ny, nth) in seen or not free(nx, ny, nth):
                continue
            ng = g + step + 0.03 * abs(st)
            heapq.heappush(openq, (ng + w * max(0.0, goal_prog - prog(nx, ny)), ng, (nx, ny, nth), k))
    info = {'expanded': cnt, 'ms': round(1000 * (time.perf_counter() - t0)), 'start_free': free(x, y, yaw)}
    if found is None:
        return None, info
    path = []
    while found is not None:
        nd, found = par[found]; path.append(nd)
    return np.array(path[::-1]), info
