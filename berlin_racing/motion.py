"""Track geometry and the motion estimate shared by planning and control."""
import json
import math
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import numpy as np
from PIL import Image
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.interpolate import CubicSpline
from scipy.ndimage import distance_transform_edt
import yaml

from .topics import WALL_FIX_TOPIC


class Course:
    # __init__ 함수는 Kimwoo666 담당
    def __init__(self, path):
        meta = yaml.safe_load((path / (path.name + '.yaml')).read_text())
        pixels = np.asarray(Image.open(path / meta['image']).convert('L'))[::-1]
        self.resolution = float(meta['resolution'])
        self.origin = np.asarray(meta['origin'][:2], dtype=float)
        self.distance = np.ascontiguousarray(
            distance_transform_edt(pixels > 210) * self.resolution
        )
        signed = self.distance - distance_transform_edt(pixels <= 210) * self.resolution
        self.wall_field = signed - np.sign(signed)*self.resolution*.5
        self.wall_gradients = np.gradient(self.wall_field, self.resolution)
        vehicle = yaml.safe_load((path.parent.parent/'config/SIM/sim_params.yaml').read_text())
        self.half_length = .5*float(vehicle['length'])
        self.half_width = .5*float(vehicle['width'])
        # The LiDAR sits ahead of the body centre. Protect both the physical
        # bumper and the forward clearance measured about the LiDAR.
        axle_span = float(vehicle['lf'])+float(vehicle['lr'])
        self.pullaway_nose = max(self.half_length, .27+.5*axle_span)
        keys = ('mu', 'C_Sf', 'C_Sr', 'lf', 'lr', 'h', 'm', 'I', 's_min', 's_max',
                'sv_min', 'sv_max', 'v_switch', 'a_max', 'v_min', 'v_max')
        self.vehicle = tuple(float(vehicle[key]) for key in keys)
        data = json.loads((path / 'global_waypoints.json').read_text())
        points = data['global_traj_wpnts_iqp']['wpnts']
        s = np.array([point['s_m'] for point in points])
        xy = np.array([(point['x_m'],point['y_m']) for point in points])
        speed = np.array([point['vx_mps'] for point in points])
        xy[-1] = xy[0]
        self.length = s[-1]
        self.center = CubicSpline(s, xy, bc_type='periodic')
        self.speed = CubicSpline(s, np.r_[speed[:-1],speed[0]], bc_type='periodic')
        self.sample_s = np.arange(0., self.length, .065)
        self.samples = self.center(self.sample_s)

    # frames 함수는 Kimwoo666 담당
    def frames(self, progress):
        progress = np.asarray(progress) % self.length
        tangent = self.center(progress, 1)
        normal = np.stack((-tangent[..., 1], tangent[..., 0]), axis=-1)
        normal /= np.linalg.norm(normal, axis=-1, keepdims=True)
        return self.center(progress), normal

    # position 함수는 Kimwoo666 담당
    def position(self, progress, lateral):
        center, normal = self.frames(progress)
        return center + normal * np.asarray(lateral)[..., None]

    # project 함수는 Kimwoo666 담당
    def project(self, xy):
        index = np.argmin(np.sum((self.samples-xy)**2, axis=1))
        progress = self.sample_s[index]
        first = self.center(progress, 1)
        progress += np.dot(xy-self.samples[index], first) / np.dot(first, first)
        center, normal = self.frames(progress)
        return progress % self.length, np.dot(xy-center, normal)



# heading_of 함수는 Kimwoo666 담당
def heading_of(q):
    return math.atan2(2.*(q.w*q.z + q.x*q.y), 1.-2.*(q.y*q.y + q.z*q.z))


# stamp_of 함수는 Kimwoo666 담당
def stamp_of(header):
    return header.stamp.sec + header.stamp.nanosec * 1.e-9


# odometry 함수는 Kimwoo666 담당
def odometry(message):
    pos = message.pose.pose.position
    velocity = message.twist.twist
    return (np.array([pos.x, pos.y]), heading_of(message.pose.pose.orientation),
            max(velocity.linear.x, 0.), velocity.angular.z, stamp_of(message.header),
            time.monotonic())


class MotionNode(Node):
    # __init__ 함수는 Kimwoo666 담당
    def __init__(self, name, course):
        super().__init__(name)
        self.course = course
        self.pose = self.localization = None
        self.pose_discontinuous = False
        self.wall_agreement = 0
        self.last_agreement_stamp = -math.inf
        self.create_subscription(Odometry, '/car_state/odom', self.read_pose, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, WALL_FIX_TOPIC, self.read_wall_fix, qos_profile_sensor_data)

    # read_pose 함수는 Kimwoo666 담당
    def read_pose(self, message):
        self.accept_pose(odometry(message))

    # accept_pose 함수는 Kimwoo666 담당
    def accept_pose(self, incoming):
        if self.pose is not None and self.localization is not None:
            xy, angle, speed, rate, _, received = self.pose
            dt = incoming[5]-received
            if 0. < dt < .18:
                reach = max(speed,incoming[2])*dt+.45
                turn = max(abs(rate),abs(incoming[3]))*dt+.28
                if (np.linalg.norm(incoming[0]-xy) > reach or
                        abs(math.remainder(incoming[1]-angle,math.tau)) > turn):
                    self.pose_discontinuous = True
                    self.wall_agreement = 0
        self.pose = incoming

    # read_wall_fix 함수는 Kimwoo666 담당
    def read_wall_fix(self, message):
        pos = message.pose.position
        self.localization = (np.array([pos.x, pos.y]), heading_of(message.pose.orientation),
                             stamp_of(message.header), time.monotonic())

    # predict_pose 함수는 Kimwoo666 담당
    def predict_pose(self, now, command_time):
        xy, yaw, speed, yaw_rate, stamp, received = self.pose
        age = np.clip(command_time - stamp, .015, .085)
        middle_yaw = yaw + yaw_rate*age*.5
        xy = xy + speed*age*np.array([math.cos(middle_yaw), math.sin(middle_yaw)])
        yaw += yaw_rate*age
        checked = False
        if self.localization is not None:
            position, angle, scan_stamp, updated = self.localization
            elapsed = command_time-scan_stamp
            if 0. <= elapsed <= .14 and now-updated <= .12:
                middle = angle+yaw_rate*elapsed*.5
                localized = position+speed*elapsed*np.array([math.cos(middle), math.sin(middle)])
                weight = np.clip(1.-(elapsed-.065)/.075, 0., 1.)
                if self.pose_discontinuous:
                    checked = True
                    if scan_stamp != self.last_agreement_stamp:
                        self.last_agreement_stamp = scan_stamp
                        aligned = (np.linalg.norm(localized-xy) < .24 and
                                   abs(math.remainder(angle+yaw_rate*elapsed-yaw,math.tau)) < .14)
                        self.wall_agreement = self.wall_agreement+1 if aligned else 0
                        if self.wall_agreement >= 3:
                            self.pose_discontinuous = False
                    weight = 1.
                xy += weight*(localized-xy)
                yaw += weight*math.remainder(angle+yaw_rate*elapsed-yaw, math.tau)

        if self.pose_discontinuous and not checked:
            received = -math.inf
        return xy, yaw, speed, yaw_rate, stamp, received
