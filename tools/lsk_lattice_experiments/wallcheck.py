import json, sys, math
import numpy as np, yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt
# wallcheck.py x y : map wall distance and Frenet position of a point; plus a d-profile of free space
folder = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/'
meta = yaml.safe_load(open(folder + 'berlin.yaml'))
img = np.array(Image.open(folder + meta['image']).convert('L'))
res = meta['resolution']; ox, oy = meta['origin'][:2]; H, W = img.shape
edt = distance_transform_edt(~(img < 128)) * res
w = json.load(open(folder + 'global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[p['x_m'], p['y_m'], p['s_m'], p['psi_rad']] for p in w])


def wd(x, y):
    c = int((x - ox) / res); r = H - 1 - int((y - oy) / res)
    return edt[min(max(r, 0), H - 1), min(max(c, 0), W - 1)]


x, y = float(sys.argv[1]), float(sys.argv[2])
i = np.argmin((X[:, 0] - x) ** 2 + (X[:, 1] - y) ** 2)
d = -np.sin(X[i, 3]) * (x - X[i, 0]) + np.cos(X[i, 3]) * (y - X[i, 1])
print('point s %.2f d %.2f wall_dist %.3f' % (X[i, 2], d, wd(x, y)))
for s in np.arange(X[i, 2] - 2, X[i, 2] + 3.1, 0.5):
    j = np.argmin(np.abs(X[:, 2] - s))
    row = []
    for dd in (-1.2, -1.0, -0.9, -0.8, -0.7, -0.6, -0.5):
        px = X[j, 0] - math.sin(X[j, 3]) * dd; py = X[j, 1] + math.cos(X[j, 3]) * dd
        row.append('%.2f' % wd(px, py))
    print('s %.1f  wall_dist at d=-1.2..-0.5: %s' % (s, ' '.join(row)))
