#!/usr/bin/env python3
"""Operator helper: place the car at the first raceline waypoint with /initialpose for ~3 s.

The race manager leaves start placement to the operator (/initialpose); the simulator moves the car
and the particle filter initialises from the same message. Uses only the map's raceline file.
Usage: ros2 run lattice_planner start_pose <path/to/global_waypoints.json>
"""
import json, math, sys
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped


# main 함수는 이석규 담당
def main():
    rclpy.init()
    n = rclpy.create_node('start_pose')
    pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    w = json.load(open(sys.argv[1]))['global_traj_wpnts_iqp']['wpnts'][0]
    m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'
    m.pose.pose.position.x, m.pose.pose.position.y = w['x_m'], w['y_m']
    m.pose.pose.orientation.z = math.sin(w['psi_rad'] / 2); m.pose.pose.orientation.w = math.cos(w['psi_rad'] / 2)
    for _ in range(30):
        m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m); rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
