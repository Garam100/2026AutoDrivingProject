import sys
import numpy as np, yaml
from PIL import Image, ImageDraw
# plotsnap.py SNAP.npz OUT.png : map crop with remembered hits (red), box outlines (blue), path (green), car (black)
folder = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/'
meta = yaml.safe_load(open(folder + 'berlin.yaml'))
img = Image.open(folder + meta['image']).convert('RGB')
res = meta['resolution']; ox, oy = meta['origin'][:2]; H = img.size[1]
z = np.load(sys.argv[1])
cx, cy = z['pose'][0], z['pose'][1]


def px(p):
    return ((p[:, 0] - ox) / res, H - 1 - (p[:, 1] - oy) / res)


scale = 4
c0, r0 = (cx - ox) / res, H - 1 - (cy - oy) / res
box = (int(c0 - 120), int(r0 - 120), int(c0 + 120), int(r0 + 120))
im = img.crop(box).resize((240 * scale, 240 * scale), Image.NEAREST)
dr = ImageDraw.Draw(im)


def draw(pts, color, r=2):
    if len(pts) == 0:
        return
    u, v = px(pts)
    for a, b in zip((u - box[0]) * scale, (v - box[1]) * scale):
        dr.ellipse([a - r, b - r, a + r, b + r], fill=color)


draw(z['mem'], (255, 0, 0), 2)
draw(z['obs'], (0, 0, 255), 2)
draw(z['path'], (0, 170, 0), 3)
draw(np.array([[cx, cy]]), (0, 0, 0), 6)
im.save(sys.argv[2])
print('saved', sys.argv[2])
