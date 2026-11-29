"""eq_square.py OLD.py NEW.py : fit_visible_square must give identical results; also times both."""
import sys, time, importlib.util
import numpy as np


def load(p, n):
    spec = importlib.util.spec_from_file_location(n, p); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


A, B = load(sys.argv[1], 'a'), load(sys.argv[2], 'b')
rng = np.random.default_rng(3)
# the helper alone against numpy on random rows with NaNs (odd/even counts, all-NaN rows)
for _ in range(300):
    a = rng.normal(size=(int(rng.integers(1, 40)), int(rng.integers(1, 60))))
    a[rng.random(a.shape) < rng.random()] = np.nan
    with np.errstate(all='ignore'):
        import warnings; warnings.simplefilter('ignore')
        ref = np.nanmedian(a, axis=1)
    assert np.array_equal(ref, B._row_nanmedian(a), equal_nan=True)
# whole fits: one or two visible faces of a 0.3 m box, noise, random pose and sensor position
ta = tb = 0.0; same = fits = 0; N = 400
for k in range(N):
    side, yaw = 0.3, rng.uniform(0, np.pi / 2); c = rng.uniform(-3, 3, 2)
    R = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
    u = np.linspace(-.15, .15, int(rng.integers(5, 25)))
    faces = [np.stack([u, np.full_like(u, -.15)], 1)]
    if rng.random() < 0.7:
        faces.append(np.stack([np.full_like(u, -.15), u], 1))
    pts = np.concatenate(faces) @ R.T + c + rng.normal(0, rng.choice([0.0, 0.003, 0.01]), (sum(len(f) for f in faces), 2))
    sensor = c + R @ np.array([-1.5, -1.5]) * rng.uniform(0.5, 2)
    t0 = time.perf_counter(); fa = A.fit_visible_square(pts, sensor, side); t1 = time.perf_counter()
    fb = B.fit_visible_square(pts, sensor, side); t2 = time.perf_counter()
    ta += t1 - t0; tb += t2 - t1
    if fa is None or fb is None:
        assert fa is None and fb is None, f'case {k}: one fit is None'
        same += 1; continue
    fits += 1
    assert np.array_equal(np.asarray(fa.corners), np.asarray(fb.corners)), f'case {k}: corners differ'
    same += 1
print(f'IDENTICAL {same}/{N} (fits {fits}); mean old {1000 * ta / N:.2f} ms, new {1000 * tb / N:.2f} ms')
