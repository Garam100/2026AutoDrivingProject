"""Fast forward-only Hybrid A* on a local clearance grid (shared by lattice_pp.py and offline tests).

Collision: a local distance grid = min(map wall distance, distance to obstacle points), built once per
search with scipy's EDT, so a footprint check is 4 array look-ups.  Goal: progress along the raceline
(arc length) of at least `goal_prog` m with heading within 0.6 rad of the raceline -- not a point on the
raceline, which may itself be blocked.  After the PythonRobotics HybridAStar idea (A. Sakai)."""
import heapq, math, time
import numpy as np
from scipy.ndimage import distance_transform_edt

WB, MAXST = 0.3302, 0.4189


# hybrid_astar 함수는 이석규 담당
def hybrid_astar(x, y, yaw, wall_dist_fn, obs, s_of, psi_of, L, offs, rad, goal_prog=3.5, margin=0.02,
                 budget=0.4, half=4.5, cell=0.05, step=0.2, res_xy=0.1, res_th=math.radians(7.5), w=2.0, steer_max=None):
    """Returns (path Nx3 or None, info). s_of(xy Nx2) -> s array; psi_of(s array) -> raceline heading."""
    t0 = time.perf_counter()
    n = int(2 * half / cell)
    gx0, gy0 = x - half, y - half
    cx = gx0 + (np.arange(n) + 0.5) * cell
    cy = gy0 + (np.arange(n) + 0.5) * cell
    GX, GY = np.meshgrid(cx, cy)                       # [row=y, col=x]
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

    # free 함수는 이석규 담당
    def free(px, py, th):
        c = ((px + offs * co(th) - gx0) / cell).astype(int); r = ((py + offs * si(th) - gy0) / cell).astype(int)
        if c.min() < 0 or r.min() < 0 or c.max() >= n or r.max() >= n:
            return False
        return bool(np.all(clear[r, c] >= need))

    s0 = float(s_of(np.array([[x, y]]))[0])
    SP = (s_of(np.stack([GX.ravel(), GY.ravel()], 1)) - s0) % L      # raceline progress of every cell
    SP = np.where(SP < L / 2, SP, -1.0).reshape(n, n)
    # geodesic distance from the start through cells the car centre can occupy: progress cannot
    # jump across a thin wall the way the nearest-raceline-point projection does near a hairpin tip
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import dijkstra
    fr = (clear >= 0.155).ravel()
    sc = min(max(int((x - gx0) / cell), 0), n - 1); sr = min(max(int((y - gy0) / cell), 0), n - 1)
    fr[sr * n + sc] = True
    idx = np.arange(n * n).reshape(n, n)
    rows, cols, wts = [], [], []
    for dr, dc, wv in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, 1.4142), (1, -1, 1.4142)):
        A = idx[max(0, -dr):n - max(0, dr), max(0, -dc):n - max(0, dc)]
        B = idx[max(0, dr):n - max(0, -dr), max(0, dc):n - max(0, -dc)]
        A, B = A.ravel(), B.ravel()
        ok = fr[A] & fr[B]
        rows.append(A[ok]); cols.append(B[ok]); wts.append(np.full(ok.sum(), wv * cell))
    G = coo_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))), shape=(n * n, n * n)).tocsr()
    GEO = dijkstra(G, directed=False, indices=sr * n + sc, limit=goal_prog + 3.0).reshape(n, n)
    PG = np.where(np.isfinite(GEO) & (SP >= 0) & (SP > GEO - 1.0) & (SP < GEO + 1.0), np.minimum(GEO, SP), 0.0)

    # prog 함수는 이석규 담당
    def prog(px, py):
        c = int((px - gx0) / cell); r = int((py - gy0) / cell)
        if c < 0 or r < 0 or c >= n or r >= n:
            return 0.0
        return float(PG[r, c])

    nth_bins = int(round(2 * math.pi / res_th))
    key = lambda px, py, t: (int(round(px / res_xy)), int(round(py / res_xy)), int(round(t / res_th)) % nth_bins)
    sm = MAXST if steer_max is None else min(MAXST, steer_max)
    steers = (-sm, -0.28, -0.14, 0.0, 0.14, 0.28, sm)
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
            c = int((nd[0] - gx0) / cell); r = int((nd[1] - gy0) / cell)
            sg = (s0 + SP[r, c]) % L             # heading of the nearest raceline point, not of s0 + pr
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
