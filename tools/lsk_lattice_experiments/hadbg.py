import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
d = np.load('/tmp/ha_dbg.npz'); gx0, gy0, cell = d['ext']; n = d['PG'].shape[0]
ext = [gx0, gx0 + n * cell, gy0, gy0 + n * cell]
fig, ax = plt.subplots(1, 3, figsize=(15, 5))
for a, k in zip(ax, ['PG', 'SP', 'GEO']):
    v = np.where(np.isfinite(d[k]), d[k], -1); v = np.clip(v, -1, 8)
    im = a.imshow(v, origin='lower', extent=ext); a.contour(d['clear'], [0.155], colors='w', origin='lower', extent=ext); a.set_title(k); fig.colorbar(im, ax=a)
fig.savefig('/home/misys/shared_dir/claude_work/lattice_pp/hadbg.png', dpi=80)
