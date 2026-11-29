#!/usr/bin/env python3
"""Development measurement only: save raw scans with the ground-truth pose at their stamp, so the scan can be
compared offline against ray casts of the map. Also records which nodes publish /scan."""
import math, bisect
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ScanEval(Node):
    def __init__(self):
        super().__init__('scan_eval')
        self.gt = deque(maxlen=3000)
        self.pending = deque(maxlen=200)
        self.rows = []
        self.meta = None
        self.create_subscription(Odometry, '/car_state/odom_GT', self.gt_cb, 200)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 50)
        self.create_timer(5.0, self.report)

    def gt_cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose
        self.gt.append((t, p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.linear.x))
        while self.pending and self.pending[0][0] <= t:
            self.match(self.pending.popleft())

    def scan_cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.meta is None:
            self.meta = (m.angle_min, m.angle_max, m.angle_increment, len(m.ranges), m.header.frame_id)
        self.pending.append((t, np.asarray(m.ranges, dtype=np.float32), m.header.frame_id))

    def match(self, s):
        if len(self.rows) >= 1500:
            return
        t = s[0]; g = self.gt
        ts = [q[0] for q in g]
        j = bisect.bisect_left(ts, t)
        if j <= 0 or j >= len(g):
            return
        a, b = g[j - 1], g[j]
        f = (t - a[0]) / max(b[0] - a[0], 1e-9)
        dy = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        self.rows.append((t, a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * dy, a[4], s[1]))

    def report(self):
        pubs = [(i.node_name, i.node_namespace) for i in self.get_publishers_info_by_topic('/scan')]
        self.get_logger().info(f'SCANSTAT rows {len(self.rows)} meta {self.meta} publishers {pubs}')
        if self.rows:
            np.savez('/tmp/scaneval.npz', t=np.array([r[0] for r in self.rows]),
                     pose=np.array([r[1:5] for r in self.rows]), ranges=np.stack([r[5] for r in self.rows]),
                     meta=np.array(self.meta[:4]))


def main():
    rclpy.init(); n = ScanEval()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        n.report()


if __name__ == '__main__':
    main()
