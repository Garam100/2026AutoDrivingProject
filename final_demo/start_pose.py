#!/usr/bin/env python3
"""Send the start pose of sim.yaml on /initialpose: the message an RViz 2D Pose Estimate click sends.

usage: start_pose.py            the start pose the simulator was launched with (sim.yaml sx, sy, stheta)
       start_pose.py X Y THETA  any other pose
Waits until the simulator and the particle filter both listen, so it can be started right after the launch.
"""
import math
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped

SIM = '/home/misys/forza_ws/race_stack/install/stack_master/share/stack_master/config/SIM/sim.yaml'


# main 함수는 이석규 담당
# main 함수는 이석규 담당
def main():
    if len(sys.argv) == 4:
        x, y, heading = map(float, sys.argv[1:4])
    else:
        with open(SIM) as stream:
            bridge = yaml.safe_load(stream)['bridge']['ros__parameters']
        x, y, heading = (float(bridge[key]) for key in ('sx', 'sy', 'stheta'))
    rclpy.init()
    node = rclpy.create_node('start_pose')
    publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    deadline = time.monotonic() + 120.
    while publisher.get_subscription_count() < 2:  # simulator and particle filter
        if not rclpy.ok():  # Ctrl+C: rclpy only shuts its context down, the loop has to leave by itself
            sys.exit(130)
        if time.monotonic() > deadline:
            print('[오류] 시뮬레이터 또는 위치 추정기가 120초 안에 준비되지 않았습니다.', flush=True)
            sys.exit(1)
        rclpy.spin_once(node, timeout_sec=0.2)
    time.sleep(1.0)
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    pose.pose.pose.position.x, pose.pose.pose.position.y = x, y
    pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
    pose.header.stamp = node.get_clock().now().to_msg()
    publisher.publish(pose)  # once: every message moves the car in the simulator
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f'start pose sent: x {x:.3f} y {y:.3f} heading {heading:.4f}', flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
