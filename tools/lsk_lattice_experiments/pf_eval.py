#!/usr/bin/env python3
"""Development measurement only: particle-filter pose error against simulator ground truth.
PF messages are buffered and compared once ground truth covers their stamp (PF stamps run slightly
ahead of the newest GT message). Prints a summary every 5 s and saves raw samples to /tmp/pfeval.npy."""
import math, bisect
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class PFEval(Node):
    def __init__(self):
        super().__init__('pf_eval')
        self.gt = deque(maxlen=3000)
        self.pending = deque(maxlen=500)
        self.err = []
        self.npf = 0
        self.drop = 0
        self.create_subscription(Odometry, '/car_state/odom_GT', self.gt_cb, 200)
        self.create_subscription(PoseStamped, '/pf/viz/inferred_pose', self.pf_cb, 50)
        self.create_timer(5.0, self.report)

    def gt_cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose
        self.gt.append((t, p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.linear.x))
        while self.pending and self.pending[0][0] <= t:
            self.match(self.pending.popleft())

    def pf_cb(self, m):
        self.npf += 1
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.pending.append((t, m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation)))

    def match(self, pf):
        t = pf[0]
        g = self.gt
        ts = [q[0] for q in g]
        j = bisect.bisect_left(ts, t)
        if j <= 0 or j >= len(g) or ts[j] - ts[j - 1] > 0.1:
            self.drop += 1
            return
        a, b = g[j - 1], g[j]
        f = (t - a[0]) / max(b[0] - a[0], 1e-9)
        gx, gy = a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])
        gyaw = a[3] + f * wrap(b[3] - a[3])
        e = math.hypot(pf[1] - gx, pf[2] - gy)
        self.err.append((t, e, abs(wrap(pf[3] - gyaw)), a[4], pf[1], pf[2], gx, gy))

    def report(self):
        self.get_logger().info(f'PFSTAT pf_msgs {self.npf} dropped {self.drop} matched {len(self.err)}')
        if not self.err:
            return
        a = np.array(self.err)
        np.save('/tmp/pfeval.npy', a)
        r = a[-220:]
        self.get_logger().info(f'PFERR all n {len(a)} median {np.median(a[:, 1]):.3f} p90 {np.percentile(a[:, 1], 90):.3f} '
                               f'max {a[:, 1].max():.2f} >0.5m {np.mean(a[:, 1] > 0.5) * 100:.0f}% | last5s median '
                               f'{np.median(r[:, 1]):.3f} max {r[:, 1].max():.2f} yaw p90 {np.percentile(r[:, 2], 90):.3f} v {r[:, 3].mean():.1f}')


def main():
    rclpy.init(); n = PFEval()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        n.report()


if __name__ == '__main__':
    main()
