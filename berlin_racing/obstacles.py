"""Receive obstacle geometry from our tracker or the team's standard ROS topic."""
import math
import time

from f110_msgs.msg import ObstacleArray
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud

from .topics import FOOTPRINT_TOPIC, OBSTACLE_TOPIC


class ObstacleInput:
    # __init__ 함수는 Kimwoo666 담당
    def __init__(self, node, course, team_obstacles, updated=None):
        self.course = course
        self.updated = updated
        self.centers = self.footprints = np.empty((0, 3))
        self.received = -math.inf
        if team_obstacles:
            node.create_subscription(ObstacleArray, OBSTACLE_TOPIC, self.read_standard,
                                     qos_profile_sensor_data)
        else:
            node.create_subscription(PointCloud, FOOTPRINT_TOPIC, self.read_footprints,
                                     qos_profile_sensor_data)

    # read_footprints 함수는 Kimwoo666 담당
    def read_footprints(self, message):
        channels = {channel.name: channel.values for channel in message.channels}
        radius, is_center = channels.get('radius_m', []), channels.get('is_center', [])
        if len(message.points) != len(radius) or len(radius) != len(is_center):
            return
        footprints = np.asarray([(point.x, point.y, r) for point,r in zip(message.points,radius)],
                                dtype=float).reshape(-1, 3)
        if not np.all(np.isfinite(footprints)) or np.any(footprints[:, 2] <= 0.):
            return
        self.footprints = footprints
        self.centers = footprints[np.asarray(is_center, dtype=bool)]
        self.received = time.monotonic()
        if self.updated is not None:
            self.updated(self.centers)

    # read_standard 함수는 Kimwoo666 담당
    def read_standard(self, message):
        obstacles = []
        for obstacle in message.obstacles:
            s, d = obstacle.s_center, obstacle.d_center
            values = s, d, obstacle.size, obstacle.d_left, obstacle.d_right
            if obstacle.is_actually_a_gap or not all(math.isfinite(value) for value in values):
                continue
            radius = max(.5*obstacle.size, abs(d-obstacle.d_left), abs(d-obstacle.d_right))
            if radius > 0.:
                obstacles.append((*self.course.position(s, d), radius))
        self.centers = self.footprints = np.asarray(obstacles, dtype=float).reshape(-1, 3)
        self.received = time.monotonic()
        if self.updated is not None:
            self.updated(self.centers)

    # current 함수는 Kimwoo666 담당
    def current(self, now):
        if now-self.received >= .30:
            return None
        return self.centers, self.footprints
