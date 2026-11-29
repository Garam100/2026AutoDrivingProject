import glob
import numpy as np
# memstat.py : remembered obstacle points vs map wall distance
fs = sorted(glob.glob('/tmp/lattice_mem_*.npy'))
print('files', len(fs))
for f in fs[-6:]:
    a = np.load(f)
    if a.shape[1] < 7:
        continue
    s, d, dl, dr, wd, x, y = a.T
    print(f[-14:], len(a), 'wall_dist pct0/10/50/90', np.percentile(wd, [0, 10, 50, 90]).round(2),
          'frac wd<0.2', round(float((wd < 0.2).mean()), 2), 's range', round(s.min(), 1), round(s.max(), 1))
