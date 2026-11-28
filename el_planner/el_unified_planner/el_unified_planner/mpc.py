"""Spatial (s-domain) kinematic path MPC solved as a sparse QP with OSQP.

State  x_k = [d_k, e_k]   lateral offset from the raceline and heading error
Input  u_k = kappa_k      curvature of the planned path (steering = atan(L * kappa))
Model  (linearised about the raceline, step ds in arc length)
    d_{k+1} = d_k + ds*e_k + 0.5*ds^2*(u_k - kr_k)
    e_{k+1} = e_k + ds*(u_k - kr_k)
Cost   sum q_d d^2 + q_e e^2 + r_u (u - kr)^2 + r_du (du_k - dkr_k)^2 + terminal + slack
       (the rate term penalises changes of the deviation u - kr, so following the
        raceline exactly costs nothing; penalising du alone made the MPC cut corners)
Constr lower_k - sl_k <= d_k <= upper_k + sl_k,  sl_k >= 0,  |u_k| <= kappa_max

The corridor (track + chosen obstacle sides) enters as linear bounds on d, as in
Liniger et al. 2015. The linear model only shapes the path; collision clearance is
checked in exact Frenet coordinates by the corridor bounds. The same QP is solved
every cycle, with or without obstacles. Slack keeps the QP feasible at all times.
"""
from dataclasses import dataclass

import numpy as np
import osqp
import scipy.sparse as sp


@dataclass
class MpcParams:
    N: int = 40
    ds: float = 0.2
    q_d: float = 3.0
    q_e: float = 0.5
    r_u: float = 2.0
    r_du: float = 20.0
    q_d_term: float = 5.0
    q_e_term: float = 5.0
    w_slack_lin: float = 200.0
    w_slack_quad: float = 1000.0
    kappa_max: float = 1.3


class PathMPC:
    def __init__(self, p: MpcParams):
        self.p = p
        N = p.N
        self.N = N
        self.n = 4 * N + 3
        self._build()
        self.prob = osqp.OSQP()
        self.prob.setup(P=self.P, q=np.zeros(self.n), A=self.A, l=self.l0, u=self.u0,
                        verbose=False, eps_abs=1e-3, eps_rel=1e-3, max_iter=4000)

    # variable indices
    def id(self, k):
        return k

    def ie(self, k):
        return self.N + 1 + k

    def iu(self, k):
        return 2 * self.N + 2 + k

    def isl(self, k):
        return 3 * self.N + 2 + k

    def _build(self):
        p, N, n = self.p, self.N, self.n
        P = sp.lil_matrix((n, n))
        for k in range(N):
            P[self.id(k), self.id(k)] += 2 * p.q_d
            P[self.ie(k), self.ie(k)] += 2 * p.q_e
        P[self.id(N), self.id(N)] += 2 * p.q_d_term
        P[self.ie(N), self.ie(N)] += 2 * p.q_e_term
        for k in range(N):
            P[self.iu(k), self.iu(k)] += 2 * p.r_u + 2 * p.r_du   # (u_0 - u_prev)^2 too
        for k in range(1, N):
            a, b = self.iu(k), self.iu(k - 1)
            P[b, b] += 2 * p.r_du
            P[a, b] -= 2 * p.r_du
            P[b, a] -= 2 * p.r_du
        for k in range(N + 1):
            P[self.isl(k), self.isl(k)] += 2 * p.w_slack_quad
        self.P = sp.triu(P.tocsc(), format='csc')

        A = sp.lil_matrix((2 + 2 * N + 2 * (N + 1) + N + (N + 1), n))
        r = 0
        # initial state
        A[r, self.id(0)] = 1.0; r += 1
        A[r, self.ie(0)] = 1.0; r += 1
        self.r_dyn = r
        ds = p.ds
        for k in range(N):
            A[r, self.id(k + 1)] = 1.0
            A[r, self.id(k)] = -1.0
            A[r, self.ie(k)] = -ds
            A[r, self.iu(k)] = -0.5 * ds * ds
            r += 1
            A[r, self.ie(k + 1)] = 1.0
            A[r, self.ie(k)] = -1.0
            A[r, self.iu(k)] = -ds
            r += 1
        self.r_up = r
        for k in range(N + 1):          # d_k - sl_k <= upper_k
            A[r, self.id(k)] = 1.0
            A[r, self.isl(k)] = -1.0
            r += 1
        self.r_lo = r
        for k in range(N + 1):          # d_k + sl_k >= lower_k
            A[r, self.id(k)] = 1.0
            A[r, self.isl(k)] = 1.0
            r += 1
        self.r_u = r
        for k in range(N):
            A[r, self.iu(k)] = 1.0
            r += 1
        self.r_sl = r
        for k in range(N + 1):
            A[r, self.isl(k)] = 1.0
            r += 1
        self.A = A.tocsc()
        m = r
        self.l0 = np.full(m, -np.inf)
        self.u0 = np.full(m, np.inf)
        self.l0[0:2] = 0.0
        self.u0[0:2] = 0.0
        self.l0[self.r_dyn:self.r_up] = 0.0
        self.u0[self.r_dyn:self.r_up] = 0.0
        self.l0[self.r_u:self.r_sl] = -p.kappa_max
        self.u0[self.r_u:self.r_sl] = p.kappa_max
        self.l0[self.r_sl:] = 0.0

    def solve(self, d0, e0, kr, lower, upper, u_prev):
        """kr, lower, upper: arrays of length N+1. Returns (d, e, u, slack) or None."""
        p, N = self.p, self.N
        ds = p.ds
        q = np.zeros(self.n)
        for k in range(N):
            q[self.iu(k)] += -2 * p.r_u * kr[k]
        q[self.iu(0)] += -2 * p.r_du * u_prev
        # r_du * ((u_k - u_{k-1}) - (kr_k - kr_{k-1}))^2 : linear part
        for k in range(1, N):
            dkr = kr[k] - kr[k - 1]
            q[self.iu(k)] += -2 * p.r_du * dkr
            q[self.iu(k - 1)] += 2 * p.r_du * dkr
        for k in range(N + 1):
            q[self.isl(k)] += p.w_slack_lin

        l = self.l0.copy()
        u = self.u0.copy()
        l[0] = u[0] = d0
        l[1] = u[1] = e0
        for k in range(N):
            l[self.r_dyn + 2 * k] = u[self.r_dyn + 2 * k] = -0.5 * ds * ds * kr[k]
            l[self.r_dyn + 2 * k + 1] = u[self.r_dyn + 2 * k + 1] = -ds * kr[k]
        u[self.r_up:self.r_lo] = upper
        l[self.r_lo:self.r_u] = lower

        self.prob.update(q=q, l=l, u=u)
        res = self.prob.solve()
        status = str(res.info.status).lower()
        # osqp 1.x: prim_res, osqp 0.6.x: pri_res
        prim_res = getattr(res.info, 'prim_res', getattr(res.info, 'pri_res', np.inf))
        self.last_status = f'{status} ({res.info.iter} iter, prim_res {prim_res:.1e})'
        if res.x is None or not np.all(np.isfinite(res.x)):
            return None
        # An iterate that hit max_iter is still usable when it satisfies the constraints
        # (model and corridor) to within 1 cm; anything else goes to the fallback path.
        converged = status.startswith('solved')
        usable = 'maximum iterations' in status and prim_res < 1e-2
        if not (converged or usable):
            return None
        x = res.x
        d = x[self.id(0):self.id(N) + 1]
        e = x[self.ie(0):self.ie(N) + 1]
        uu = x[self.iu(0):self.iu(N - 1) + 1]
        sl = x[self.isl(0):self.isl(N) + 1]
        return d, e, uu, sl
