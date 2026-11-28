"""Periodic Frenet reference built from the global raceline (/global_waypoints).

Frenet convention (checked against frenet_conversion.get_cartesian):
    d > 0 is to the LEFT of the raceline, x = X(s) - d*sin(psi), y = Y(s) + d*cos(psi).
No rclpy here so it can be used from the offline check script.
"""
import numpy as np


def wrap_angle(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


class RefTrack:
    def __init__(self, s, x, y, d_left, d_right):
        s = np.asarray(s, dtype=float)
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        d_left = np.abs(np.asarray(d_left, dtype=float))
        d_right = np.abs(np.asarray(d_right, dtype=float))

        # The waypoint list is closed (last point == first point): drop the duplicate.
        if np.hypot(x[-1] - x[0], y[-1] - y[0]) < 0.05:
            self.length = float(s[-1])
            s, x, y, d_left, d_right = s[:-1], x[:-1], y[:-1], d_left[:-1], d_right[:-1]
        else:
            self.length = float(s[-1] + np.hypot(x[-1] - x[0], y[-1] - y[0]))

        # Heading and curvature from the geometry itself (periodic central differences).
        dx = (np.roll(x, -1) - np.roll(x, 1))
        dy = (np.roll(y, -1) - np.roll(y, 1))
        psi = np.arctan2(dy, dx)
        ds = np.roll(s, -1) - np.roll(s, 1)
        ds[0] += self.length
        ds[-1] += self.length
        kappa = wrap_angle(np.roll(psi, -1) - np.roll(psi, 1)) / ds
        # light periodic smoothing of curvature (5 points ~ 0.5 m)
        k = np.ones(5) / 5.0
        kappa = np.convolve(np.concatenate([kappa[-2:], kappa, kappa[:2]]), k, mode='valid')

        self._s = np.append(s, self.length)
        self._x = np.append(x, x[0])
        self._y = np.append(y, y[0])
        self._c = np.append(np.cos(psi), np.cos(psi[0]))
        self._sn = np.append(np.sin(psi), np.sin(psi[0]))
        self._k = np.append(kappa, kappa[0])
        self._dl = np.append(d_left, d_left[0])
        self._dr = np.append(d_right, d_right[0])
        self._v_s = None
        self._v = None

    def set_speed(self, s, v):
        """Speed profile from /global_waypoints_scaled (same closed-list convention)."""
        s = np.asarray(s, dtype=float)
        v = np.asarray(v, dtype=float)
        if len(s) > 1 and s[-1] >= self.length - 1e-6:
            s, v = s[:-1], v[:-1]
        self._v_s = np.append(s, self.length)
        self._v = np.append(v, v[0])

    @property
    def has_speed(self):
        return self._v is not None

    def _i(self, s, arr):
        return np.interp(np.mod(s, self.length), self._s, arr)

    def xy(self, s):
        return self._i(s, self._x), self._i(s, self._y)

    def psi(self, s):
        return np.arctan2(self._i(s, self._sn), self._i(s, self._c))

    def kappa(self, s):
        return self._i(s, self._k)

    def d_left(self, s):
        return self._i(s, self._dl)

    def d_right(self, s):
        return self._i(s, self._dr)

    def speed(self, s):
        return np.interp(np.mod(s, self.length), self._v_s, self._v)

    def to_cartesian(self, s, d):
        x, y = self.xy(s)
        p = self.psi(s)
        return x - d * np.sin(p), y + d * np.cos(p)

    def rel_s(self, s_target, s_ref):
        """Signed arc distance s_target - s_ref wrapped to [-L/2, L/2)."""
        L = self.length
        return (np.asarray(s_target) - s_ref + 0.5 * L) % L - 0.5 * L
