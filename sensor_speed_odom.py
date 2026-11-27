"""Publish planar velocity from successive LiDAR scans for the race EKF."""

import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
from scipy.spatial import cKDTree


# scan_geometry 함수는 Kimwoo666 담당
def scan_geometry(ranges, angle_min, angle_step, laser_offset):
    indices = np.arange(0, len(ranges), 4)
    distance = np.asarray(ranges)[indices]
    valid = np.isfinite(distance) & (distance > .12) & (distance < 12.)
    angle = angle_min + angle_step * indices[valid]
    points = np.column_stack((laser_offset + distance[valid] * np.cos(angle),
                              distance[valid] * np.sin(angle)))
    if len(points) < 45:
        return points, points[:0], points[:0]

    # Exclude normals at depth jumps and across missing beams.
    before = points[1:-1] - points[:-2]
    after = points[2:] - points[1:-1]
    along = before + after
    continuous = (np.diff(indices[valid]) == 4)
    interior = (continuous[:-1] & continuous[1:]
                & (np.linalg.norm(before, axis=1) < .30)
                & (np.linalg.norm(after, axis=1) < .30)
                & (np.linalg.norm(along, axis=1) > 1.e-5))
    tangents = along[interior]
    normals = np.column_stack((-tangents[:, 1], tangents[:, 0]))
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    return points, points[1:-1][interior], normals


# match_motion 함수는 Kimwoo666 담당
def match_motion(points, reference, normals, tree, initial):
    """Estimate the current vehicle frame's rigid transform into the previous one."""
    parameters = np.array(initial, dtype=float)
    for _ in range(6):
        c, s = math.cos(parameters[2]), math.sin(parameters[2])
        rotated = points @ np.array([[c, s], [-s, c]])
        distance, index = tree.query(rotated + parameters[:2])
        valid = distance < .32
        if np.count_nonzero(valid) < 40:
            return None
        sample = rotated[valid]
        normal = normals[index[valid]]
        difference = sample + parameters[:2] - reference[index[valid]]
        residual = np.sum(difference * normal, axis=1)
        jacobian = np.column_stack((normal,
            sample[:, 0] * normal[:, 1] - sample[:, 1] * normal[:, 0]))
        weight = 1. / (1. + (residual / .045)**2)
        hessian = jacobian.T @ (weight[:, None] * jacobian)
        if np.linalg.eigvalsh(hessian)[0] < 1.8:
            return None
        update = np.linalg.solve(hessian, -(jacobian.T @ (weight * residual)))
        parameters += update
        if np.linalg.norm(update) < .00025:
            break
    if np.median(np.abs(residual)) > .045 or not np.all(np.isfinite(parameters)):
        return None
    return parameters


# main 함수는 Kimwoo666 담당
def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    parser = argparse.ArgumentParser()
    parser.add_argument('--laser-offset', type=float, required=True)
    parser.add_argument('--audit', type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = Node('lidar_speed_estimator')
    publisher = node.create_publisher(Odometry, '/sensor_speed/odom', 10)
    previous = None
    motion = np.zeros(3)
    measured_at = None
    audit_rows = []
    discovered = {}
    published = rejected = 0
    gap_max = 0.

    # scan_callback 함수는 Kimwoo666 담당
    def scan_callback(scan):
        nonlocal previous, motion, measured_at, published, rejected, gap_max
        stamp = scan.header.stamp.sec + 1.e-9 * scan.header.stamp.nanosec
        dt = stamp - previous[0] if previous is not None else math.inf
        if 0. <= dt < .029:
            return
        points, reference, normals = scan_geometry(scan.ranges, scan.angle_min,
                                                   scan.angle_increment, args.laser_offset)
        old = previous
        previous = (stamp, reference, normals, cKDTree(reference)) if len(reference) >= 40 else None
        if old is None or previous is None or not .029 <= dt <= .13:
            motion[:] = 0.
            return

        offset = match_motion(points, old[1], old[2], old[3], motion * dt)
        if offset is None or np.linalg.norm(offset[:2]) > 14. * dt or abs(offset[2]) > 7. * dt:
            rejected += 1
            motion[:] = 0.
            return
        motion = offset / dt
        # The translation spans two body orientations. Rotate to the midpoint.
        c, s = math.cos(.5 * offset[2]), math.sin(.5 * offset[2])
        vx, vy = c * motion[0] + s * motion[1], -s * motion[0] + c * motion[1]
        msg = Odometry()
        msg.header.stamp = scan.header.stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'car_state/base_link'
        msg.pose.pose.orientation.w = 1.
        msg.twist.twist.linear.x = float(vx)
        msg.twist.twist.linear.y = float(vy)
        msg.twist.covariance[0] = .012
        msg.twist.covariance[7] = .026
        publisher.publish(msg)
        if measured_at is not None:
            gap_max = max(gap_max, stamp - measured_at)
        measured_at = stamp
        published += 1
        if args.audit is not None:
            audit_rows.append((stamp, dt, float(vx), float(vy), float(motion[2])))
        if published == 8:
            print('sensor_speed_ready', flush=True)

    node.create_subscription(LaserScan, '/scan', scan_callback, qos_profile_sensor_data)

    # check_wiring 함수는 Kimwoo666 담당
    def check_wiring():
        if args.audit is None:
            return
        nodes = set(node.get_node_names_and_namespaces())
        chain = ('ekf_filter_node', 'particle_filter', 'frenet_odom_republisher')
        if any((name, '/') not in nodes for name in chain):
            return
        for name in chain:
            discovered[name] = dict(node.get_subscriber_names_and_types_by_node(name, '/'))
        if ('/sensor_speed/odom' in discovered['ekf_filter_node']
                and '/early_fusion/odom' in discovered['particle_filter']
                and '/early_fusion/odom' in discovered['frenet_odom_republisher']
                and '/pf/viz/inferred_pose' in discovered['frenet_odom_republisher']
                and not any(topic.endswith('_GT') for topics in discovered.values()
                            for topic in topics)):
            (args.audit / 'sensor-speed-graph.json').write_text(json.dumps(dict(
                ekf=sorted(discovered['ekf_filter_node']),
                particle_filter=sorted(discovered['particle_filter']),
                republisher=sorted(discovered['frenet_odom_republisher']),
                input='/scan', output='/sensor_speed/odom'), indent=2) + '\n')
            node.destroy_timer(wiring_timer)

    wiring_timer = node.create_timer(.25, check_wiring)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if args.audit is not None:
            (args.audit / 'sensor-speed-discovered.json').write_text(
                json.dumps(discovered, indent=2) + '\n')
            with (args.audit / 'sensor-speed.csv').open('x') as stream:
                stream.write('stamp,interval_s,vx_mps,vy_mps,yaw_rate_radps\n')
                for row in audit_rows:
                    stream.write(','.join(str(value) for value in row) + '\n')
        print(f'sensor_speed published={published} rejected={rejected} max_gap_s={gap_max:.3f}',
              flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
