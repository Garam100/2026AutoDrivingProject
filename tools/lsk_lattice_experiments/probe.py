#!/usr/bin/env python3
"""Check how well lidar hits land on mapped walls for several pose/laser conventions."""
import math, time, sys, os
import numpy as np, yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt
import rclpy, tf2_ros
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

folder = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/'
meta = yaml.safe_load(open(folder + 'berlin.yaml'))
img = np.array(Image.open(folder + meta['image']).convert('L'))
res = meta['resolution']; ox, oy = meta['origin'][:2]; H, W = img.shape
edt = distance_transform_edt(~(img < 128)) * res


def wd(p):
    c = np.clip(((p[:, 0] - ox) / res).astype(int), 0, W - 1); r = np.clip(H - 1 - ((p[:, 1] - oy) / res).astype(int), 0, H - 1)
    return edt[r, c]


def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


rclpy.init(); n = rclpy.create_node('probe')
buf = tf2_ros.Buffer(); tl = tf2_ros.TransformListener(buf, n)
st = {}
n.create_subscription(Odometry, '/car_state/odom_GT', lambda m: st.__setitem__('odom', m), 10)
n.create_subscription(LaserScan, '/scan', lambda m: st.__setitem__('scan', m), 10)
t0 = time.time()
while time.time() - t0 < 8:
    rclpy.spin_once(n, timeout_sec=0.1)
scan, odom = st.get('scan'), st.get('odom')
print('have scan', scan is not None, 'odom', odom is not None, 'scan frame', scan.header.frame_id if scan else None,
      'odom frame', odom.header.frame_id if odom else None, odom.child_frame_id if odom else None)
r = np.asarray(scan.ranges); a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
ok = np.isfinite(r) & (r < 8); r, a = r[ok], a[ok]
px, py = odom.pose.pose.position.x, odom.pose.pose.position.y; pyaw = yaw_of(odom.pose.pose.orientation)
for off in (0.0, 0.27, -0.27):
    lx, ly = px + math.cos(pyaw) * off, py + math.sin(pyaw) * off
    pts = np.stack([lx + r * np.cos(a + pyaw), ly + r * np.sin(a + pyaw)], 1)
    d = wd(pts)
    print('pose+offset %.2f: median wall dist %.3f, frac<0.10 %.2f' % (off, np.median(d), (d < 0.1).mean()))
try:
    tf = buf.lookup_transform('map', scan.header.frame_id, rclpy.time.Time())
    t = tf.transform.translation; yaw = yaw_of(tf.transform.rotation)
    pts = np.stack([t.x + r * np.cos(a + yaw), t.y + r * np.sin(a + yaw)], 1); d = wd(pts)
    print('TF map->%s: median wall dist %.3f, frac<0.10 %.2f; tf pos (%.2f,%.2f) odom pos (%.2f,%.2f)' % (
        scan.header.frame_id, np.median(d), (d < 0.1).mean(), t.x, t.y, px, py))
except Exception as e:
    print('tf fail', e)
