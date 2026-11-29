#!/usr/bin/env python3
"""ringplot.py RUN IDS [out.png] : last rolling snapshots before a crash vs the true obstacle boxes."""
import glob, json, math, os, sys
import numpy as np, yaml
from PIL import Image
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from race_manager.placement import generate_candidates
from race_manager.track import Track

R = '/home/misys/shared_dir/claude_work/lattice_pp/results/' + sys.argv[1]
MAPD = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin'
wp = os.path.join(MAPD, 'global_waypoints.json')
cfg = yaml.safe_load(open('/home/misys/forza_ws/race_stack/install/race_manager/share/race_manager/config/race_manager_params.yaml'))['obstacle_spawner']['ros__parameters']
cands = generate_candidates(Track(wp), size=cfg['obstacle_size'], wall_margin=cfg['wall_margin'], car_width=cfg['car_width'],
                            squeeze_clearance=cfg['squeeze_clearance'], spacing=cfg['candidate_spacing'],
                            d_step=cfg['candidate_d_step'], thetas=list(cfg['candidate_thetas']),
                            exclusion_ahead=cfg['exclusion_ahead'], exclusion_behind=cfg['exclusion_behind'],
                            min_severity=cfg['min_severity'])
byid = {c.id: c for c in cands}
boxes = [byid[i] for i in sys.argv[2].split(',') if i in byid]
snaps = [dict(np.load(f)) for f in glob.glob(R + '/debug/lattice_ring_*.npz')]
snaps.sort(key=lambda d: float(d['t']))
ym = [f for f in os.listdir(MAPD) if f.endswith('.yaml') and 'speed' not in f][0]
meta = yaml.safe_load(open(os.path.join(MAPD, ym)))
img = np.array(Image.open(os.path.join(MAPD, meta['image'])).convert('L'))
res = meta['resolution']; ox, oy = meta['origin'][:2]; H, W = img.shape
X = np.array([[w['x_m'], w['y_m']] for w in json.load(open(wp))['global_traj_wpnts_iqp']['wpnts']])
sel = snaps[-6:]
fig, axs = plt.subplots(2, 3, figsize=(15, 10))
for ax, d in zip(axs.ravel(), sel):
    ax.imshow(img < 128, cmap='gray_r', extent=[ox, ox + W * res, oy, oy + H * res], origin='upper')
    ax.plot(X[:, 0], X[:, 1], 'b-', lw=0.4)
    for b in boxes:
        h = cfg['obstacle_size'] / 2; c, s = math.cos(b.theta), math.sin(b.theta)
        q = np.array([[-h, -h], [h, -h], [h, h], [-h, h], [-h, -h]])
        ax.plot(b.x + c * q[:, 0] - s * q[:, 1], b.y + s * q[:, 0] + c * q[:, 1], 'r-', lw=1.5)
    if len(d['mem']): ax.plot(d['mem'][:, 0], d['mem'][:, 1], '.', color='orange', ms=1)
    if len(d['obs']): ax.plot(d['obs'][:, 0], d['obs'][:, 1], 'm.', ms=1.5)
    p = d['path']; ax.plot(p[:, 0], p[:, 1], 'g-')
    x, y, th = d['pose']; c, s = math.cos(th), math.sin(th)
    q = np.array([[-0.29, -0.155], [0.29, -0.155], [0.29, 0.155], [-0.29, 0.155], [-0.29, -0.155]])
    ax.plot(x + c * q[:, 0] - s * q[:, 1], y + s * q[:, 0] + c * q[:, 1], 'k-')
    ax.set_xlim(x - 2.5, x + 2.5); ax.set_ylim(y - 2.5, y + 2.5); ax.set_aspect('equal')
    ax.set_title(f"t {float(d['t']) - float(sel[-1]['t']):+.2f} v_cmd {float(d['speed']):.1f} st {float(d['steer']):+.2f} ha {int(d['ha'])}")
fig.tight_layout(); fig.savefig(sys.argv[3] if len(sys.argv) > 3 else R + '/ring.png', dpi=70)
print('saved')
