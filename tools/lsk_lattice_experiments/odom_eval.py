#!/usr/bin/env python3
"""Development measurement only: compare odometry sources' motion (speed, heading change) with ground truth.
Saves raw samples to /tmp/odomeval_<topic>.npy on every report."""
import math, sys
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class OdomEval(Node):
    def __init__(self):
        super().__init__('odom_eval')
        self.rec = {}
        topics = ['/car_state/odom_GT', '/early_fusion/odom', '/odom', '/ego_racecar/odom']
        for tp in topics:
            self.rec[tp] = []
            self.create_subscription(Odometry, tp, lambda m, tp=tp: self.cb(tp, m), 200)
        self.rec['imu'] = []
        for tp in ['/imu', '/sensors/imu', '/sensors/imu/raw', '/imu/data']:
            self.create_subscription(Imu, tp, lambda m, tp=tp: self.imu(tp, m), 200)
        self.create_timer(5.0, self.report)

    def cb(self, tp, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose
        self.rec[tp].append((t, p.position.x, p.position.y, yaw_of(p.orientation),
                             m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z))

    def imu(self, tp, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.rec['imu'].append((t, m.angular_velocity.z, m.linear_acceleration.x, m.linear_acceleration.y, hash(tp) % 1000))

    def report(self):
        line = []
        for tp, r in self.rec.items():
            if r:
                np.save('/tmp/odomeval_' + tp.strip('/').replace('/', '_') + '.npy', np.array(r))
            line.append(f'{tp}:{len(r)}')
        self.get_logger().info('ODOMSTAT ' + ' '.join(line))


def main():
    rclpy.init(); n = OdomEval()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        n.report()


if __name__ == '__main__':
    main()
