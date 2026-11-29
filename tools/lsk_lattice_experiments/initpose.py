#!/usr/bin/env python3
"""Publish /initialpose at the first raceline waypoint for ~2 s (start placement only)."""
import json, math, sys, time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

rclpy.init()
n = rclpy.create_node('initpose_pub')
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
w = json.load(open(sys.argv[1]))['global_traj_wpnts_iqp']['wpnts'][0]
m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'
m.pose.pose.position.x, m.pose.pose.position.y = w['x_m'], w['y_m']
m.pose.pose.orientation.z = math.sin(w['psi_rad'] / 2); m.pose.pose.orientation.w = math.cos(w['psi_rad'] / 2)
for _ in range(30):
    m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m); rclpy.spin_once(n, timeout_sec=0.1)
n.destroy_node(); rclpy.shutdown()
