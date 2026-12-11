"""Track obstacle footprints from registered LiDAR and official detections."""
from collections import deque
from dataclasses import dataclass
import math
import time

from f110_msgs.msg import Obstacle, ObstacleArray
from geometry_msgs.msg import Point32, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.ndimage import map_coordinates
from sensor_msgs.msg import ChannelFloat32, LaserScan, PointCloud
from tf2_msgs.msg import TFMessage

from .motion import odometry
from .topics import DETECTOR_TF_TOPIC, FOOTPRINT_TOPIC, OBSTACLE_TOPIC, WALL_FIX_TOPIC


@dataclass
class Track:
    xy: np.ndarray
    radius: float
    seen: float
    count: int
    full_seen: bool
    surface: np.ndarray
    surface_at: float
    clear_frames: int = 0
    identifier: int = 0


# match_walls 함수는 Kimwoo666 담당
def match_walls(field, gradients, origin, resolution, scan_xy, xy, yaw):
    """Refine the PF pose against mapped walls. Unmatched returns are excluded."""
    offset = np.zeros(3)
    inlier_radius = .25

    # evaluate 함수는 Kimwoo666 담당
    def evaluate(candidate):
        angle = yaw + candidate[2]
        c, s = math.cos(angle), math.sin(angle)
        rotated = scan_xy @ np.array([[c, s], [-s, c]])
        grid = (rotated + xy + candidate[:2] - origin) / resolution - .5
        coords = grid[:, ::-1].T
        residual = map_coordinates(field, coords, order=1, mode='constant', cval=-1.)
        loss = np.mean(np.minimum(residual**2, inlier_radius**2))
        return residual, loss, coords, rotated

    residual, initial_loss, coords, rotated = evaluate(offset)
    loss = initial_loss
    for _ in range(5):
        valid = np.abs(residual) < inlier_radius
        if np.count_nonzero(valid) < 24:
            break
        dx = map_coordinates(gradients[1], coords[:, valid], order=1)
        dy = map_coordinates(gradients[0], coords[:, valid], order=1)
        local = rotated[valid]
        jacobian = np.column_stack((dx, dy, -dx*local[:,1]+dy*local[:,0]))
        weights = 1. / (1. + (residual[valid]/.075)**2)
        curvature = jacobian.T @ (weights[:, None]*jacobian)
        if np.linalg.eigvalsh(curvature)[0] < 3.:
            break
        gradient = jacobian.T @ (weights*residual[valid])
        delta = np.linalg.solve(curvature + np.diag([1., 1., 7.]), -gradient)
        trial = offset + np.clip(delta, [-.10,-.10,-.045], [.10,.10,.045])
        if np.linalg.norm(trial[:2]) > .36 or abs(trial[2]) > .145:
            break
        result = evaluate(trial)
        if result[1] >= loss:
            break
        offset = trial
        residual, loss, coords, rotated = result
    if (loss < initial_loss-.0012 or loss < .0045) and np.count_nonzero(abs(residual)<.095) >= 24:
        return offset
    return None


# obstacle_surfaces 함수는 Kimwoo666 담당
def obstacle_surfaces(scan, laser, yaw, course, wall_margin=.12, visible_ends=False):
    """Group LiDAR returns in mapped free space that terminate before the wall."""
    depths = np.asarray(scan.ranges)[::2]
    rays = np.flatnonzero((.18 < depths) & (depths < 7.))
    bearings = yaw + scan.angle_min + 2.*scan.angle_increment*rays
    points = laser + depths[rays,None]*np.column_stack((np.cos(bearings), np.sin(bearings)))
    grid = (points-course.origin)/course.resolution-.5
    walls = map_coordinates(course.wall_field, grid[:,::-1].T, order=1, cval=-1.)
    interior = walls > wall_margin
    points, rays = points[interior], rays[interior]
    if len(points) < 4:
        return
    gaps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    discontinuities = np.flatnonzero((np.diff(rays)>2) | (gaps>.085))+1
    for cluster, cluster_rays in zip(np.split(points, discontinuities),
                                     np.split(rays, discontinuities)):
        if len(cluster) < 4:
            continue
        if visible_ends:
            first, last = cluster_rays[0], cluster_rays[-1]
            if (first == 0 or last+1 == len(depths)
                    or depths[first-1] < depths[first]+.10
                    or depths[last+1] < depths[last]+.10):
                continue
        surface = cluster.mean(axis=0)
        centered = cluster-surface
        eigenvalues, axes = np.linalg.eigh(centered.T@centered)
        span = np.ptp(centered@axes[:,1])
        if not .035 <= span <= .63:
            continue
        ray = surface-laser
        inward = ray/max(np.linalg.norm(ray), .1)
        depth = .11
        if eigenvalues[0] < .045*eigenvalues[1]:
            normal = axes[:,0]
            if np.dot(normal,inward) < 0.:
                normal = -normal
            inward = normal
            depth = np.clip(span*.5, .09, .15)
        center = surface + depth*inward
        radius = np.clip(span*.54, .20, .29)
        yield center, radius, surface, span >= .09


class ObstacleTracker(Node):
    # __init__ 함수는 Kimwoo666 담당 (수정: 이석규)
    def __init__(self, course):
        super().__init__('berlin_obstacle_tracker')
        self.course = course
        self.pose = None
        self.scan_frame = None  # (수정: 이석규) frame name of /scan, for relay_detector_tf
        self.detector_tf = self.create_publisher(TFMessage, DETECTOR_TF_TOPIC, 100)  # (수정: 이석규)
        self.tracks, self.detector_tracks = [], []
        self.detector_stamp = -math.inf
        self.next_id = 0
        self.detector_paths = self.cleared_detector_tracks = 0
        self.closer_pf_scan_pairs = self.unregistered_obstacle_scans = self.long_detection_frames = 0
        self.last_localization = 0.
        self.pf_scan_times = deque(maxlen=12)
        self.wall_fix = self.create_publisher(PoseStamped, WALL_FIX_TOPIC, 3)
        self.obstacles = self.create_publisher(ObstacleArray, OBSTACLE_TOPIC, 3)
        self.footprints = self.create_publisher(PointCloud, FOOTPRINT_TOPIC, 3)
        self.create_subscription(Odometry, '/car_state/odom', self.read_pose, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.read_scan, qos_profile_sensor_data)
        self.create_subscription(ObstacleArray, '/perception/detection/raw_obstacles',
                                 self.read_detector, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf', self.read_pf_transform, qos_profile_sensor_data)

    # read_pose 함수는 Kimwoo666 담당
    def read_pose(self, message):
        self.pose = odometry(message)

    # read_pf_transform 함수는 Kimwoo666 담당 (수정: 이석규)
    def read_pf_transform(self, message):
        for transform in message.transforms:
            if transform.header.frame_id != 'map' or transform.child_frame_id != 'laser':
                continue
            position = transform.transform.translation
            q = transform.transform.rotation
            yaw = math.atan2(2.*(q.w*q.z+q.x*q.y), 1.-2.*(q.y*q.y+q.z*q.z))
            h = transform.header.stamp
            stamp = h.sec+h.nanosec*1.e-9
            self.pf_scan_times.append((stamp, position.x, position.y, yaw))
            self.relay_detector_tf(transform, yaw)  # (수정: 이석규)

    # relay_detector_tf 함수는 이석규 담당
    def relay_detector_tf(self, transform, yaw):
        """Give the stock detect node the particle filter pose. detect places obstacles on the map with
        TF map -> <scan frame>; on /tf that transform comes from the simulator's true pose (ground truth).
        The PF's transform is republished here under the scan's frame name, and detect is started with /tf
        remapped to this topic, so the PF is its only pose source. The PF's map -> laser transform holds the
        base link position (the PF subtracts the laser offset), so the .27 m laser offset is added back."""
        if self.scan_frame is None:
            return
        relayed = TransformStamped(header=transform.header, child_frame_id=self.scan_frame)
        relayed.transform.rotation = transform.transform.rotation
        relayed.transform.translation.x = transform.transform.translation.x+.27*math.cos(yaw)
        relayed.transform.translation.y = transform.transform.translation.y+.27*math.sin(yaw)
        self.detector_tf.publish(TFMessage(transforms=[relayed]))

    # scan_pose_stamp 함수는 Kimwoo666 담당
    def scan_pose_stamp(self, xy, yaw, published):
        for stamp, x, y, heading in reversed(self.pf_scan_times):
            if (0. < published-stamp < .14 and abs(x-xy[0]) < 1.e-5
                    and abs(y-xy[1]) < 1.e-5
                    and abs(math.remainder(yaw-heading, math.tau)) < 1.e-5):
                return stamp
        return published

    # read_scan 함수는 Kimwoo666 담당 (수정: 이석규)
    def read_scan(self, message):
        self.scan_frame = message.header.frame_id  # (수정: 이석규)
        now = time.monotonic()
        if self.pose is None or now-self.last_localization < .048:
            return
        self.last_localization = now
        xy, yaw, speed, yaw_rate, odom_stamp, _ = self.pose
        scan_stamp = message.header.stamp.sec + message.header.stamp.nanosec*1.e-9
        # Pair the LiDAR frame with the PF acquisition stamp independently
        # of the controller's low-latency pose extrapolation.
        source = self.scan_pose_stamp(xy, yaw, odom_stamp)
        dt = scan_stamp-source
        if not -.04 <= dt <= .12:
            source = odom_stamp
            dt = scan_stamp-source
            if not -.04 <= dt <= .11:
                return
        self.closer_pf_scan_pairs += source < odom_stamp
        direction = yaw+yaw_rate*dt*.5
        predicted = xy+speed*dt*np.array([math.cos(direction), math.sin(direction)])
        headings = message.angle_min + message.angle_increment*np.arange(0, len(message.ranges), 8)
        ranges = np.asarray(message.ranges)[::8]
        usable = (.25 < ranges) & (ranges < 5.25)
        rays = np.column_stack((.27+ranges[usable]*np.cos(headings[usable]),
                                 ranges[usable]*np.sin(headings[usable])))
        course = self.course
        angle = yaw+yaw_rate*dt
        correction = None
        if len(rays) >= 36:
            correction = match_walls(course.wall_field, course.wall_gradients, course.origin,
                                     course.resolution, rays, predicted, angle)
        if correction is not None:
            angle += correction[2]
            position = predicted + correction[:2]
            fix = PoseStamped()
            fix.header.frame_id = 'map'
            fix.header.stamp = message.header.stamp
            fix.pose.position.x, fix.pose.position.y = map(float, position)
            fix.pose.orientation.z = math.sin(.5*angle)
            fix.pose.orientation.w = math.cos(.5*angle)
            self.wall_fix.publish(fix)
            laser = position + .27*np.array([math.cos(angle), math.sin(angle)])
            self.update_tracks(obstacle_surfaces(message, laser, angle, course), laser, now)
            self.clear_detector_tracks(message,laser,angle)
        else:
            # Localization and detection consume the same scan. A poor wall
            # match need not discard a distinct return far inside free space.
            laser = predicted+.27*np.array([math.cos(angle), math.sin(angle)])
            observations = obstacle_surfaces(message, laser, angle, course, wall_margin=.27,
                                             visible_ends=True)
            near_limit = min(3.4, 1.15+.40*speed)
            stop_preview = min(6.4, 1.0+.13*speed+speed**2/(2.*6.6))
            detected = []
            far_seen = False
            for item in observations:
                if not item[3]:
                    continue
                surface = item[2]
                distance = np.linalg.norm(surface-laser)
                if distance >= max(near_limit, stop_preview):
                    continue
                if distance >= near_limit:
                    grid = (surface-course.origin)/course.resolution-.5
                    clearance = map_coordinates(course.wall_field, grid[::-1, None],
                                                order=1, cval=-1.)[0]
                    if clearance <= .35:
                        continue
                    far_seen = True
                detected.append(item)
            if detected:
                self.update_tracks(detected, laser, now)
                self.unregistered_obstacle_scans += 1
                self.long_detection_frames += far_seen
        self.publish_tracks(now)

    # read_detector 함수는 Kimwoo666 담당
    def read_detector(self, message):
        # These detections come from time-stamped LiDAR and the map/laser TF.
        if self.pose is None or message.header.frame_id != 'map':
            return
        stamp = message.header.stamp.sec+message.header.stamp.nanosec*1.e-9
        if stamp <= self.detector_stamp or not -.025 <= time.time()-stamp <= .16:
            return
        self.detector_stamp = stamp
        now = time.monotonic()
        observed = []
        course = self.course
        for item in message.obstacles:
            s, d, size = item.s_center, item.d_center, item.size
            if item.is_actually_a_gap or not (math.isfinite(s) and math.isfinite(d) and .08 <= size <= .66):
                continue
            xy = course.position(s,d)
            radius = float(np.clip(.60*size,.21,.30))
            grid = (xy-course.origin)/course.resolution-.5
            room = map_coordinates(course.wall_field, grid[::-1,None], order=1, cval=-1.)[0]
            if room >= radius+.05:
                observed.append((xy,radius,xy,True))
        self.update_tracks(observed,self.pose[0],now,self.detector_tracks,.78)

    # clear_detector_tracks 함수는 Kimwoo666 담당
    def clear_detector_tracks(self, scan, laser, yaw):
        # A missing detection is not evidence of free space around a corner.
        # Clear a confirmed obstacle after consecutive scans see past it.
        if not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0.:
            return
        depths = np.asarray(scan.ranges)
        kept = []
        for track in self.detector_tracks:
            dx,dy = track.xy-laser
            distance = math.hypot(dx,dy)
            bearing = math.remainder(math.atan2(dy,dx)-yaw,math.tau)
            center = round((bearing-scan.angle_min)/scan.angle_increment)
            half = max(2,min(14,int(.12/(max(distance,.55)*scan.angle_increment))))
            clear = False
            if .8 < distance < 7. and half <= center < len(depths)-half:
                rays = depths[center-half:center+half+1]
                clear = np.count_nonzero(rays>distance+track.radius+.10) >= .88*len(rays)
            track.clear_frames = track.clear_frames+1 if clear else 0
            if track.clear_frames < 3:
                kept.append(track)
            else:
                self.cleared_detector_tracks += 1
        self.detector_tracks[:] = kept

    # detector_holds 함수는 이석규 담당
    def detector_holds(self, track, now):
        """True for a confirmed scan track that the stock detector still reports (a live detector track
        within .38 m). Obstacles stand still, and the centre fitted from afar is within 2 cm of the real one;
        the detector's centre beside the car lies 5-14 cm toward the car and closed gaps the car was
        already passing through. Such a track stays published past its lifetime, at its own centre."""
        return track.full_seen and track.count >= 4 and any(
            other.count >= 3 and now-other.seen < .64 and np.linalg.norm(other.xy-track.xy) <= .38
            for other in self.detector_tracks)

    # update_tracks 함수는 Kimwoo666 담당 (수정: 이석규)
    def update_tracks(self, observed, laser, now, tracks=None, lifetime=.46):
        if tracks is None:
            tracks = self.tracks
        tracks[:] = [track for track in tracks if now-track.seen < lifetime
                     or (tracks is self.tracks and self.detector_holds(track, now))]
        unmatched = list(tracks)
        for xy, radius, surface, full_seen in observed:
            match = min(unmatched, key=lambda track: np.linalg.norm(track.xy-xy), default=None)
            if match is None or np.linalg.norm(match.xy-xy) > .32:
                tracks.append(Track(xy, radius, now, 1, full_seen, surface,
                                    now if full_seen else 0., identifier=self.next_id))
                self.next_id += 1
            else:
                unmatched = [track for track in unmatched if track is not match]
                weight = .36
                if match.full_seen and match.count >= 4:
                    view_distance = np.linalg.norm(match.xy-laser)
                    weight = .035 + .285*np.clip((view_distance-.80)/1.60, 0., 1.)
                    if not full_seen:
                        weight *= .35
                match.xy += weight*(xy-match.xy)
                match.radius = max(radius, .98*match.radius)
                match.count += 1
                match.seen = now
                match.clear_frames = 0
                match.full_seen |= full_seen
                if full_seen:
                    match.surface = surface
                    match.surface_at = now

    # publish_tracks 함수는 Kimwoo666 담당 (수정: 이석규)
    def publish_tracks(self, now):
        xy = self.pose[0]
        tracks = [track for track in self.tracks
                  if track.count >= (2 if track.full_seen else 3)
                  and (now-track.seen < .46 or self.detector_holds(track, now))
                  and np.linalg.norm(track.xy-xy) < 13.]
        extra = [track for track in self.detector_tracks
                 if track.count >= 3 and now-track.seen < .64
                 and np.linalg.norm(track.xy-xy) < 13.
                 and all(np.linalg.norm(track.xy-match.xy) > .38 for match in tracks)]
        tracks.extend(extra)
        self.detector_paths += bool(extra)
        obstacles = np.asarray([[*track.xy, track.radius] for track in tracks],
                               dtype=float).reshape(-1,3)
        edges = [[*track.surface, .052] for track in tracks
                 if now-track.surface_at < .15
                 and np.linalg.norm(track.surface-track.xy) > track.radius-.038]
        occupied = np.vstack((obstacles, np.asarray(edges, dtype=float).reshape(-1,3)))
        msg = ObstacleArray()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for track in tracks:
            s, d = self.course.project(track.xy)
            item = Obstacle()
            item.id = track.identifier
            item.s_center, item.d_center = float(s), float(d)
            item.s_start = float((s-track.radius) % self.course.length)
            item.s_end = float((s+track.radius) % self.course.length)
            item.d_left, item.d_right = float(d+track.radius), float(d-track.radius)
            item.size = 2.*track.radius
            item.is_static = True
            msg.obstacles.append(item)
        self.obstacles.publish(msg)

        cloud = PointCloud()
        cloud.header = msg.header
        cloud.points = [Point32(x=float(x), y=float(y)) for x,y,_ in occupied]
        cloud.channels = [
            ChannelFloat32(name='radius_m', values=occupied[:,2].tolist()),
            ChannelFloat32(name='is_center', values=[1.]*len(obstacles)+[0.]*len(edges)),
        ]
        self.footprints.publish(cloud)
