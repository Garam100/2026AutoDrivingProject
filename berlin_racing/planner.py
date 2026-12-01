"""DP lattice search, collision checking and the path speed profile."""
import math
import time

from f110_msgs.msg import Wpnt, WpntArray
from numba import njit
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from sensor_msgs.msg import LaserScan

from .motion import MotionNode
from .obstacles import ObstacleInput
from .topics import PATH_TOPIC


STEP = .25
CELL = .075
OFFSETS = np.arange(-23, 24) * CELL
MOVES = np.arange(-3, 4)
HORIZON = 49

# recovery_clearance 함수는 Kimwoo666 담당
@njit(cache=True)
def recovery_clearance(x, y, yaw, walls, occupied, origin, resolution, half_length, half_width, nose):
    """Check the rectangular footprint for a low-speed forward manoeuvre."""
    c, s = math.cos(yaw), math.sin(yaw)
    room = np.inf
    for front in (-half_length, -.5*half_length, 0., .5*half_length, half_length, nose):
        for side in (-half_width, 0., half_width):
            gx = (x + c*front - s*side - origin[0])/resolution-.5
            gy = (y + s*front + c*side - origin[1])/resolution-.5
            i, j = math.floor(gy), math.floor(gx)
            if i < 0 or j < 0 or i+1 >= walls.shape[0] or j+1 >= walls.shape[1]:
                return -np.inf
            dx, dy = gx-j, gy-i
            gap = (1-dx)*((1-dy)*walls[i,j]+dy*walls[i+1,j])
            gap += dx*((1-dy)*walls[i,j+1]+dy*walls[i+1,j+1])
            room = min(room, gap)
    for ox, oy, radius in occupied:
        dx, dy = ox-x, oy-y
        if dx*dx+dy*dy > 2.:
            continue
        forward = c*dx+s*dy
        a, b = max(forward-nose, -half_length-forward), abs(-s*dx+c*dy)-half_width
        gap = math.hypot(max(a,0.), max(b,0.)) + min(max(a,b),0.) - radius
        room = min(room, gap)
    return room


# clearance_profile 함수는 Kimwoo666 담당
@njit(cache=True)
def clearance_profile(path, heading, limits, course_field, occupied, origin, resolution,
                      half_length, half_width, nose, crawl, maximum):
    # Keep the crawl speed at the tightest footprint. Let the car build speed
    # in wider parts and start braking early enough for the next constriction.
    for i in range(len(path)-1, -1, -1):
        room = recovery_clearance(path[i,0], path[i,1], heading[i], course_field, occupied,
                                  origin, resolution, half_length, half_width, nose)
        local = min(maximum, crawl + 8.*max(room-.06, 0.))
        if i+1 < len(path):
            step = math.hypot(path[i+1,0]-path[i,0], path[i+1,1]-path[i,1])
            local = min(local, math.sqrt(limits[i+1]**2 + 6.*step))
        limits[i] = min(limits[i], local)


# forward_recovery 함수는 Kimwoo666 담당
@njit(cache=True)
def forward_recovery(xy, yaw, center, heading, walls, occupied, origin, resolution,
                     half_length, half_width, nose, max_curve):
    """Search a short forward-only path starting at the estimated vehicle pose."""
    width, depth, step = 20, 24, .10
    bends = (-max_curve, -.5*max_curve, 0., .5*max_curve, max_curve)
    tracks = np.empty((depth+1, width, 3))
    parents = np.empty((depth+1, width), dtype=np.int64)
    penalty = np.zeros(width)
    tracks[0,0] = xy[0], xy[1], yaw
    count = 1
    best_depth = 0
    best_slot = 0
    initial = recovery_clearance(xy[0],xy[1],yaw,walls,occupied,origin,resolution,
                                 half_length, half_width, nose)
    if initial < .008:
        return np.empty((0,3))
    # When starting tight, only leave along a swept path that preserves
    # the measured gap. With space available, keep a tracking reserve.
    minimum = min(initial, .030)
    candidates = np.empty((width*len(bends), 3))
    scores = np.empty(len(candidates))
    slots = np.empty(len(candidates), dtype=np.int64)
    costs = np.empty(len(candidates))
    exits = np.empty(len(candidates), dtype=np.bool_)
    for level in range(1, depth+1):
        total = 0
        for parent in range(count):
            x, y, angle = tracks[level-1,parent]
            for curve in bends:
                turn = step*curve
                hx = x + .5*step*math.cos(angle+.25*turn)
                hy = y + .5*step*math.sin(angle+.25*turn)
                first = recovery_clearance(hx,hy,angle+.5*turn,walls,occupied,
                                           origin,resolution,half_length,half_width,nose)
                nx, ny, end = x+step*math.cos(angle+.5*turn), y+step*math.sin(angle+.5*turn), angle+turn
                room = recovery_clearance(nx,ny,end,walls,occupied,origin,resolution,
                                          half_length,half_width,nose)
                if min(first,room) < minimum:
                    continue
                station = np.argmin((center[:,0]-nx)**2+(center[:,1]-ny)**2)
                angle_error = abs((end-heading[station]+np.pi) % (2.*np.pi)-np.pi)
                if angle_error > 1.25:
                    continue
                costs[total] = (penalty[parent] + .015*abs(curve)
                                + .4*max(.12-min(first,room), 0.))
                lateral = math.hypot(nx-center[station,0], ny-center[station,1])
                scores[total] = .10*station-.42*lateral-.25*angle_error+.72*min(room,.18)-costs[total]
                candidates[total] = nx,ny,end
                slots[total] = parent
                exits[total] = station >= 8 and angle_error < .86 and room >= .060
                total += 1
        count = 0
        for _ in range(total):
            index = np.argmax(scores[:total])
            x, y, angle = candidates[index]
            scores[index] = -np.inf
            duplicate = False
            for j in range(count):
                px, py, pyaw = tracks[level,j]
                if (x-px)**2 + (y-py)**2 < .038**2 and abs(angle-pyaw) < .105:
                    duplicate = True
                    break
            if duplicate:
                continue
            tracks[level,count] = candidates[index]
            parents[level,count] = slots[index]
            penalty[count] = costs[index]
            if exits[index] and level >= 11 and best_depth < level:
                best_slot, best_depth = count, level
            count += 1
            if count == width:
                break
        if count == 0:
            break
    if best_depth == 0:
        return np.empty((0,3))
    path = np.empty((best_depth+1,3))
    for level in range(best_depth,-1,-1):
        path[level] = tracks[level,best_slot]
        if level:
            best_slot = parents[level,best_slot]
    return path

# box_clear 함수는 Kimwoo666 담당
@njit(cache=True)
def box_clear(x, y, yaw, distance, obstacles, ox, oy, resolution,
              wall_floor=.166, obstacle_floor=.158):
    # Three overlapping circles cover the vehicle's full rectangular footprint.
    cosine, sine = math.cos(yaw), math.sin(yaw)
    cost = 0.0
    for advance in (-.20, 0., .20):
        px, py = x + advance * cosine, y + advance * sine
        gx = (px - ox) / resolution - .5
        gy = (py - oy) / resolution - .5
        j, i = math.floor(gx), math.floor(gy)
        if i < 0 or i + 1 >= distance.shape[0] or j < 0 or j + 1 >= distance.shape[1]:
            return np.inf
        dx, dy = gx - j, gy - i
        room = ((1-dx) * ((1-dy)*distance[i, j] + dy*distance[i+1, j])
                + dx * ((1-dy)*distance[i, j+1] + dy*distance[i+1, j+1]))
        if room < wall_floor:
            return np.inf
        cost += 16. * max(.32-room, 0.)**2
        for k in range(len(obstacles)):
            obstacle_room = (math.hypot(px-obstacles[k, 0], py-obstacles[k, 1])
                             - obstacles[k, 2])
            if obstacle_room < obstacle_floor:
                return np.inf
            cost += 28. * max(.34-obstacle_room, 0.)**2
    return cost


# corridor 함수는 Kimwoo666 담당
@njit(cache=True)
def corridor(x, y, previous, root, yaw, start_x, start_y, distance, obstacles, origin, resolution,
             curve_weight=.48):
    n, width = x.shape
    fan = len(MOVES)
    best = np.full((n, width, fan), np.inf)
    direction = np.zeros_like(best)
    parent = np.full((n, width, fan), -1, dtype=np.int8)
    middle = fan // 2
    best[0, root, middle] = 0.
    direction[0, root, middle] = yaw
    end = 0
    for row in range(1, n):
        found = False
        for j in range(width):
            for move in range(fan):
                back = j - MOVES[move]
                if back < 0 or back >= width or not np.any(np.isfinite(best[row-1, back])):
                    continue
                ax, ay = x[row-1, back], y[row-1, back]
                if row == 1:
                    ax, ay = start_x, start_y
                vx, vy = x[row,j]-ax, y[row,j]-ay
                heading = math.atan2(vy, vx)
                ds = math.hypot(vx, vy)
                if ds < .09:
                    continue
                clearance = box_clear((ax+x[row,j])*.5, (ay+y[row,j])*.5, heading,
                                      distance, obstacles, origin[0], origin[1], resolution)
                if not np.isfinite(clearance):
                    continue
                clearance += box_clear(x[row,j], y[row,j], heading, distance,
                                       obstacles, origin[0], origin[1], resolution)
                if not np.isfinite(clearance):
                    continue
                for p in range(fan):
                    if not np.isfinite(best[row-1,back,p]):
                        continue
                    delta = heading - direction[row-1,back,p]
                    delta = (delta + np.pi) % (2*np.pi) - np.pi
                    curve = abs(delta)/ds
                    if curve > (2.4 if row == 1 else 1.65):
                        continue
                    lateral = OFFSETS[j]
                    cost = (best[row-1,back,p] + curve_weight*curve**2 + 1.6*lateral**2
                            + 1.8*(lateral-previous[row])**2 + clearance)
                    if cost < best[row,j,move]:
                        best[row,j,move] = cost
                        direction[row,j,move] = heading
                        parent[row,j,move] = p
                        found = True
        if not found:
            break
        end = row
    index = np.argmin(best[end])
    j, move = index // fan, index % fan
    route = np.empty(end+1)
    for row in range(end, -1, -1):
        route[row] = OFFSETS[j]
        if row > 0:
            p = parent[row,j,move]
            j -= MOVES[move]
            move = p
    return route


# plan_clear 함수는 Kimwoo666 담당
@njit(cache=True)
def plan_clear(x, y, yaw, distance, obstacles, origin, resolution,
               wall_floor=.166, obstacle_floor=.158):
    for i in range(1, len(x)):
        if not np.isfinite(box_clear(x[i], y[i], yaw[i], distance, obstacles,
                                     origin[0], origin[1], resolution, wall_floor, obstacle_floor)):
            return False
    return True


# checked_prefix 함수는 Kimwoo666 담당
@njit(cache=True)
def checked_prefix(path, heading, closest, walls, obstacles, origin, resolution):
    end = len(path)
    for i in range(closest+1,len(path)):
        if not np.isfinite(box_clear(path[i,0],path[i,1],heading[i],walls,obstacles,
                                      origin[0],origin[1],resolution,.166,.158)):
            end = i
            break
    return end


# passband 함수는 Kimwoo666 담당
@njit(cache=True)
def passband(lattice_x, lattice_y, offsets, heading, distance, obstacles, origin, resolution):
    lower, upper = offsets.copy(), offsets.copy()
    for row in range(1, len(offsets)):
        j = np.argmin(np.abs(OFFSETS-offsets[row]))
        angle = heading[row]
        if not np.isfinite(box_clear(lattice_x[row,j], lattice_y[row,j], angle, distance,
                                     obstacles, origin[0], origin[1], resolution, .222, .202)):
            continue
        right = j-1
        while right >= 0 and np.isfinite(box_clear(lattice_x[row,right], lattice_y[row,right],
                                                  angle, distance, obstacles,
                                                  origin[0], origin[1], resolution, .222, .202)):
            lower[row] = OFFSETS[right]
            right -= 1
        left = j+1
        while left < len(OFFSETS) and np.isfinite(box_clear(lattice_x[row,left], lattice_y[row,left],
                                                          angle, distance, obstacles,
                                                          origin[0], origin[1], resolution, .222, .202)):
            upper[row] = OFFSETS[left]
            left += 1
    return lower, upper


# refine_offsets 함수는 Kimwoo666 담당
@njit(cache=True)
def refine_offsets(reference, lower, upper, curvature, length_weight):
    """Reduce path bending inside the contiguous safe interval on each slice."""
    total = len(reference)
    curvature_scale = curvature[1:-1]*STEP
    diagonal = -2.+curvature_scale**2
    bias = STEP*curvature_scale
    length_gradient = -length_weight*curvature*STEP**2
    x = np.minimum(np.maximum(reference,lower),upper)
    momentum = x.copy()
    gradient = np.empty_like(x)
    for _ in range(38):
        gradient[:] = 0.
        # Each curvature residual touches only three neighbouring offsets.
        for row in range(total-2):
            residual = momentum[row]+diagonal[row]*momentum[row+1]+momentum[row+2]+bias[row]
            gradient[row] += residual
            gradient[row+1] += diagonal[row]*residual
            gradient[row+2] += residual
        for index in range(total):
            value = gradient[index]+.034*(momentum[index]-reference[index])+length_gradient[index]
            updated = min(upper[index],max(lower[index],momentum[index]-.055*value))
            momentum[index] = updated+.72*(updated-x[index])
            x[index] = updated
    return x


# path_seconds 함수는 Kimwoo666 담당
@njit(cache=True)
def path_seconds(distances,speed,initial_speed):
    velocity = min(speed[0],max(initial_speed,.30))
    elapsed = 0.
    for i,ds in enumerate(distances):
        following = min(speed[i+1],math.sqrt(velocity**2+2.*5.2*ds))
        elapsed += 2.*ds/max(velocity+following,.20)
        velocity = following
    return elapsed


def obstacle_speed_limit(distance, curvature):
    gentle_bend = 1./(1.+5.*np.abs(curvature))
    return 3.82+.54*gentle_bend+5.*np.maximum(distance-.45,0.)


def urgent_obstacle(centers, covered, route, xy, speed):
    if len(centers) == 0 or route is None or speed <= 1.:
        return None
    if len(covered):
        distances = np.linalg.norm(centers[:,None,:2]-covered[None,:,:],axis=2)
        centers = centers[np.min(distances,axis=1)>.32]
        if not len(centers):
            return None
    _, _, path, heading, curvature, limits = route
    closest = int(np.argmin(np.sum((path-xy)**2,axis=1)))
    points = path[closest:]
    if len(points)<2:
        return None
    arc = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    tangent = np.array([math.cos(heading[closest]),math.sin(heading[closest])])
    for obj in centers:
        if np.dot(obj[:2]-points[0],tangent) <= 0.:
            continue
        separation = np.linalg.norm(points-obj[:2],axis=1)
        k = int(np.argmin(separation))
        cap = float(obstacle_speed_limit(separation[k],curvature[closest+k]))
        # Use the comfortable 3 m/s² deceleration also used for a tight passage.
        braking_distance = .10*speed+max(0.,speed*speed-cap*cap)/6.
        if cap < limits[closest+k] and cap < speed and arc[k] <= braking_distance:
            return float(arc[k]),cap
    return None


class LocalPlanner(MotionNode):
    # __init__ 함수는 Kimwoo666 담당
    def __init__(self, course, team_obstacles=False):
        super().__init__('berlin_local_planner', course)
        self.obstacle_input = ObstacleInput(self, course, team_obstacles, self.new_obstacles)
        self.planned_centers = np.empty((0,2))
        self.event_replans = 0
        self.event_examples = []
        self.route = None
        self.last_plan = self.last_scan = 0.
        self.last_valid_plan = -math.inf
        self.plan_failures = self.verified_route_holds = self.short_paths = 0
        self.early_narrow_paths = 0
        self.pending_narrow_brakes = 0
        self.passage_probes = []
        self.recovery_plans = 0
        self.recovering = False
        self.smooth_offset_paths = self.faster_path_updates = self.wider_turn_updates = 0
        self.path = self.create_publisher(WpntArray, PATH_TOPIC, 3)
        self.create_subscription(LaserScan, '/scan', self.read_scan, qos_profile_sensor_data)
        self.create_timer(.02, self.tick)

    # read_scan 함수는 Kimwoo666 담당
    def read_scan(self, _message):
        self.last_scan = time.monotonic()

    # tick 함수는 Kimwoo666 담당
    def new_obstacles(self, centers):
        now = time.monotonic()
        if self.pose is None or self.route is None or now-self.last_plan >= .085:
            return
        xy, _, speed, _, _, received = self.predict_pose(now,time.time()+.018)
        if now-received >= .22 or now-self.last_scan >= .26:
            return
        trigger = urgent_obstacle(centers,self.planned_centers,self.route,xy,speed)
        if trigger is None:
            return
        start = time.time()
        self.plan_now(first_observation=True)
        self.event_replans += 1
        if len(self.event_examples)<128:
            self.event_examples.append((round(start,4),round(time.time()-start,4),
                                        round(speed,2),round(trigger[0],2),round(trigger[1],2)))

    def tick(self):
        self.plan_now(first_observation=False)

    def plan_now(self, first_observation):
        now = time.monotonic()
        if (self.pose is None or now-self.last_scan >= .26 or
                (not first_observation and now-self.last_plan < .085)):
            return
        xy, yaw, speed, _, _, received = self.predict_pose(now, time.time()+.018)
        if now-received >= .22:
            return
        self.last_plan = now
        scene = self.obstacle_input.current(now)
        if scene is None:
            self.route = None
            self.recovering = False
            self.publish_path()
            return
        s, d = self.course.project(xy)
        self.planned_centers = scene[0][:,:2].copy()
        self.plan(xy, yaw, speed, s, d, now, *scene)
        self.publish_path()

    # publish_path 함수는 Kimwoo666 담당
    def publish_path(self):
        msg = WpntArray()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        if self.route is not None:
            progress, _, path, heading, curvature, target = self.route
            stations = np.linspace(progress[0], progress[-1], len(path)) % self.course.length
            for index, (point, yaw, bend, speed) in enumerate(zip(path, heading, curvature, target)):
                item = Wpnt()
                item.id = index
                item.x_m, item.y_m = map(float, point)
                item.s_m = float(stations[index])
                item.psi_rad, item.kappa_radpm, item.vx_mps = map(float, (yaw, bend, speed))
                msg.wpnts.append(item)
        self.path.publish(msg)

    # plan 함수는 Kimwoo666 담당
    def plan(self, xy, yaw, speed_now, s, d, now, obstacles, occupied):
        course = self.course
        progress = s + np.arange(HORIZON)*STEP
        center, normal = course.frames(progress)
        points = center[:,None,:] + normal[:,None,:]*OFFSETS[None,:,None]
        # Leave tracking room when entering the avoidance corridor at speed.
        # Preserve physical obstacle sizes for the controller's short forecast.
        planning_occupied = occupied.copy()
        planning_occupied[:len(obstacles), 2] += min(.15, .08 + .010 * speed_now)
        old = np.zeros(HORIZON)
        if self.route is not None and not self.recovering:
            before, offsets = self.route[:2]
            advance = (s-before[0]+course.length*.5) % course.length-course.length*.5
            old = np.interp(advance+progress-s, before-before[0], offsets, right=0.)
        anchor = float(np.clip(old[0], d-.22, d+.22))
        first_direction = course.center(s % course.length, 1)
        anchor_yaw = math.atan2(first_direction[1], first_direction[0])
        if self.route is not None and not self.recovering:
            anchor_yaw = float(np.interp(advance, before-before[0], self.route[3][::3]))
        lattice_x = points[:,:,0].copy()
        lattice_y = points[:,:,1].copy()
        selected = None
        narrow_route = False
        approach_room = None
        paired = False
        if len(obstacles)>=2:
            forward = sorted((course.project(o[:2])[0]-s)%course.length for o in obstacles)
            paired = forward[1]<7.5 and forward[1]-forward[0]<3.2
        searches = [] if self.recovering else [(anchor, anchor_yaw, False, .48, planning_occupied)]
        searches.append((d, yaw, True, .48, planning_occupied))
        if obstacles.size and (self.recovering or speed_now <= 3.2 or paired):
            # Explore physical-width options before the inflated corridor closes.
            searches.append((d, yaw, True, .48, occupied))
        if not self.recovering:
            searches.append((anchor, anchor_yaw, False, 1.65, planning_occupied))
        for start_d, start_yaw, from_pose, curve_weight, geometry in searches:
            wider_turn = curve_weight > .48
            full_route = selected is not None and len(selected[0]) == HORIZON
            if from_pose and full_route:
                continue
            early_narrow = geometry is occupied and speed_now>=1.8 and not self.recovering
            if early_narrow and not paired and selected is not None and len(selected[0])>=9:
                continue
            if wider_turn:
                if not full_route or not obstacles.size or speed_now < 2.5:
                    break
                _, arc, current_path, current_heading = selected
                current = self.profile(s+arc,current_path,current_heading,obstacles,HORIZON)
                if np.max(np.abs(current[2][3:79])) < .80:
                    break
                # Replanning is frequent. An improvement in the next few
                # metres should not lose to distance well beyond the turn.
                limit = path_seconds(current[0][:79],current[3][:80],speed_now)-.040
            root = int(np.argmin(np.abs(OFFSETS-start_d)))
            start_xy = center[0] + normal[0]*start_d
            offsets = corridor(lattice_x, lattice_y, old, root, start_yaw, *start_xy,
                               course.distance, geometry, course.origin, course.resolution, curve_weight)
            if geometry is occupied and len(offsets) < HORIZON:
                continue
            # A short forward corridor is usable from rest if it has a
            # checked stop at its endpoint and starts at the actual heading.
            minimum_knots = 2 if from_pose and speed_now < .65 else 4
            if wider_turn:
                if len(offsets) != HORIZON:
                    break
            elif len(offsets) < minimum_knots or (selected is not None and len(offsets) <= len(selected[0])):
                continue
            knots = progress[:len(offsets)]
            dense = np.linspace(0., knots[-1]-s, 3*len(offsets)-2)
            smooth = gaussian_filter1d(offsets, .95)
            smooth[0] = start_d
            rough_xy = course.position(knots, smooth)
            vectors = np.gradient(rough_xy, axis=0)
            angles = np.arctan2(vectors[:,1], vectors[:,0])
            lower, upper = passband(lattice_x, lattice_y, offsets, angles, course.distance,
                                    geometry, course.origin, course.resolution)
            lower[0] = upper[0] = start_d
            entry = np.clip(smooth[1], lower[1], upper[1])
            lower[1] = max(lower[1], entry-.055)
            upper[1] = min(upper[1], entry+.055)
            first = course.center(knots % course.length, 1)
            second = course.center(knots % course.length, 2)
            curve = ((first[:,0]*second[:,1]-first[:,1]*second[:,0])
                     / np.maximum(np.linalg.norm(first, axis=1)**3, 1.e-6))
            refined = refine_offsets(smooth, lower, upper, curve, 0.)
            for filtered, wall_floor, obstacle_floor, continuous in (
                (refined, .200, .183, True), (refined, .200, .183, False),
                (smooth, .166, .158, False), (offsets, .166, .158, False),
            ):
                if wider_turn and not continuous:
                    break
                if continuous and len(knots) < 4:
                    continue
                filtered = filtered.copy()
                filtered[0] = start_d
                if continuous:
                    lateral = CubicSpline(knots-s, filtered, bc_type='natural')(dense)
                else:
                    lateral = np.interp(dense, knots-s, filtered)
                path = course.position(s+dense, lateral)
                tangent = np.gradient(path, axis=0)
                heading = np.arctan2(tangent[:,1], tangent[:,0])
                if plan_clear(path[:,0].copy(), path[:,1].copy(), heading, course.distance,
                              geometry, course.origin, course.resolution,
                              wall_floor, obstacle_floor):
                    if early_narrow:
                        end = checked_prefix(path, heading, 0, course.distance, planning_occupied,
                                             course.origin, course.resolution)
                        safe = np.sum(np.linalg.norm(np.diff(path[:end],axis=0),axis=1))
                        brake = .17*speed_now+max(0.,speed_now**2-1.35**2)/6.
                        if abs(math.remainder(heading[0]-yaw,math.tau))>.27:
                            continue
                        protected = all(recovery_clearance(
                            point[0],point[1],angle,course.wall_field,occupied,course.origin,
                            course.resolution,course.half_length,course.half_width,
                            course.pullaway_nose) >= .025 for point,angle in zip(path,heading))
                        if not protected:
                            continue
                        if safe < brake:
                            if paired:
                                approach_room = safe if approach_room is None else max(approach_room,safe)
                            continue
                        self.early_narrow_paths += 1
                        if len(self.passage_probes)<32:
                            self.passage_probes.append(('commit',round(speed_now,2),round(safe,2),round(brake,2)))
                    if wider_turn:
                        trial = self.profile(s+dense,path,heading,obstacles,HORIZON)
                        controlled = np.max(np.abs(trial[2][3:79])) < np.max(np.abs(current[2][3:79]))
                        if controlled and path_seconds(trial[0][:79],trial[3][:80],speed_now) < limit:
                            selected = filtered, dense, path, heading
                            narrow_route = False
                            self.wider_turn_updates += 1
                        break
                    selected = filtered, dense, path, heading
                    narrow_route = geometry is occupied
                    self.smooth_offset_paths += int(continuous)
                    if continuous and len(offsets) == HORIZON and speed_now > 2.:
                        baseline = self.profile(s+dense,path,heading,obstacles,len(offsets))
                        best_time = path_seconds(baseline[0],baseline[3],speed_now)-.035
                        for weight in (.42,-.28):
                            shape = refine_offsets(smooth,lower,upper,curve,weight)
                            lateral = CubicSpline(knots-s,shape,bc_type='natural')(dense)
                            option = course.position(s+dense,lateral)
                            direction = np.gradient(option,axis=0)
                            angle = np.arctan2(direction[:,1],direction[:,0])
                            if not plan_clear(option[:,0].copy(),option[:,1].copy(),angle,
                                              course.distance,geometry,course.origin,course.resolution,
                                              wall_floor,obstacle_floor):
                                continue
                            profile = self.profile(s+dense,option,angle,obstacles,len(offsets))
                            seconds = path_seconds(profile[0],profile[3],speed_now)
                            if seconds < best_time:
                                best_time = seconds
                                selected = shape,dense,option,angle
                        self.faster_path_updates += selected[2] is not path
                    break
        align_for_exit = selected is not None and abs(
            math.remainder(selected[3][0]-yaw,math.tau)) <= .27
        needs_recovery = (selected is None or len(selected[0]) < 9
                          or (self.recovering and not align_for_exit))
        if needs_recovery and not self.recovering and self.route is not None:
            # Use the remaining checked corridor only until its original expiry.
            # A short fresh horizon alone does not invalidate a clear long path.
            if len(self.route[0]) >= 9:
                self.retain_checked_route(xy,yaw,speed_now,occupied,now)
                if self.route is not None:
                    return
        if speed_now < 2.6 and needs_recovery:
            reference = s+np.arange(31)*.10
            reference_xy, reference_normal = course.frames(reference)
            reference_yaw = np.arctan2(-reference_normal[:,0], reference_normal[:,1])
            vehicle = course.vehicle
            curve_limit = .94*math.tan(min(-vehicle[8],vehicle[9]))/(vehicle[3]+vehicle[4])
            escape = forward_recovery(xy,yaw,reference_xy,reference_yaw,course.wall_field,
                                      occupied,course.origin,course.resolution,
                                      course.half_length,course.half_width,course.pullaway_nose,curve_limit)
            if len(escape):
                path, heading = escape[:,:2].copy(), escape[:,2]
                arc = .10*np.arange(len(path))
                goal = np.minimum(.82,np.sqrt(2.*3.0*(arc[-1]-arc)))
                self.route = s+arc, np.zeros(len(path)), path, heading, np.gradient(heading,arc), goal
                self.last_valid_plan = now
                self.recovery_plans += 1
                self.recovering = True
                return
            if self.recovering and not align_for_exit:
                selected = None
        if selected is None:
            self.plan_failures += 1
            self.retain_checked_route(xy,yaw,speed_now,occupied,now)
            return
        offsets, dense, path, heading = selected
        progress = progress[:len(offsets)]
        _,yaw_fit,curvature,speed = self.profile(
            s+dense,path,heading,obstacles,len(offsets)
        )
        self.short_paths += len(offsets) < 4
        if narrow_route:
            clearance_profile(path,heading,speed,course.wall_field,occupied,
                              course.origin,course.resolution,course.half_length,course.half_width,course.pullaway_nose,
                              1.35,3.)
        elif approach_room is not None:
            # This path stays in the ordinary corridor while the car slows
            # for a separately verified tight passage. Do not commit to the
            # tight path until its measured stopping-distance test succeeds.
            arc = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
            remaining = np.maximum(approach_room-arc,0.)
            safe_speed = np.sqrt((3.*.17)**2+1.35**2+6.*remaining)-3.*.17
            np.minimum(speed,np.clip(safe_speed,1.35,3.),out=speed)
            self.pending_narrow_brakes+=1
            if len(self.passage_probes)<32:
                self.passage_probes.append(('brake',round(speed_now,2),round(approach_room,2),round(speed[0],2)))
        self.route = progress, offsets, path, yaw_fit, curvature, speed
        self.recovering = False
        self.last_valid_plan = now

    # retain_checked_route 함수는 Kimwoo666 담당
    def retain_checked_route(self, xy, yaw, speed, occupied, now):
        previous = self.route
        self.route = None
        if previous is None or now-self.last_valid_plan > .34:
            return
        progress, offsets, path, heading, curvature, limits = previous
        deviations = np.linalg.norm(path-xy,axis=1)
        closest = np.argmin(deviations)
        if deviations[closest] > .33 or abs(math.remainder(heading[closest]-yaw,math.tau)) > .30:
            return
        course = self.course
        end = checked_prefix(path,heading,closest,course.distance,occupied,course.origin,course.resolution)
        arc = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
        stopping_at = arc[end-1]-.29
        remaining = stopping_at-arc[closest]
        if remaining < max(.76,.17*speed+speed**2/(2.*4.2)):
            return
        stopping_limit = np.sqrt(2.*4.2*np.maximum(stopping_at-arc,0.))
        current_limits = np.minimum(limits,stopping_limit)
        self.route = progress,offsets,path,heading,curvature,current_limits
        self.last_plan = now-.045
        self.verified_route_holds += 1

    # profile 함수는 Kimwoo666 담당
    def profile(self, progress, path, heading, obstacles, knot_count):
        course = self.course
        distances = np.linalg.norm(np.diff(path, axis=0), axis=1)
        arc = np.r_[0., np.cumsum(distances)]
        yaw_fit = gaussian_filter1d(np.unwrap(heading), 2.)
        curvature = np.gradient(yaw_fit, arc)
        braking_distance = np.full(len(path), np.inf)
        if obstacles.size:
            relative = obstacles[None, :, :2] - path[:, None, :]
            distance_to_centers = np.linalg.norm(relative, axis=2)
            tangent = np.column_stack((np.cos(yaw_fit), np.sin(yaw_fit)))
            along = np.sum(relative * tangent[:, None, :], axis=2)
            # The obstacle still constrains geometry. Stop scheduling lower
            # speeds for it once the rear bumper has cleared it.
            rear_extent = self.course.pullaway_nose + obstacles[None, :, 2] + .10
            braking_distance = np.min(np.where(along < -rear_extent, np.inf,
                                               distance_to_centers), axis=1)
        open_space = np.clip((braking_distance-.52)/.85, 0., 1.)
        reference_speed = (1.+.235*open_space)*course.speed(progress % course.length)
        grip = course.vehicle[0]*9.81
        lateral_budget = grip*(.967+.012*open_space)
        turn_speed = np.sqrt(lateral_budget/np.maximum(np.abs(curvature), .065))
        obstacle_speed = obstacle_speed_limit(braking_distance,curvature)
        speed = np.minimum(np.minimum(reference_speed, turn_speed), obstacle_speed)
        if knot_count < 4:
            speed = np.minimum(speed, .55)
        if knot_count < HORIZON:
            speed[-1] = 0.
        for i in range(len(speed)-2, -1, -1):
            speed[i] = min(speed[i], math.sqrt(speed[i+1]**2 + 2.*5.8*distances[i]))
        return distances,yaw_fit,curvature,speed

# warmup 함수는 Kimwoo666 담당
def warmup(course):
    occupied = np.zeros((0, 3))
    center, normal = course.frames(np.arange(4)*STEP)
    points = center[:, None, :]+normal[:, None, :]*OFFSETS[None, :, None]
    xs, ys = points[:, :, 0].copy(), points[:, :, 1].copy()
    map_args = course.origin, course.resolution
    corridor(xs, ys, np.zeros(4), len(OFFSETS)//2, 0., *center[0],
             course.distance, occupied, *map_args, .48)
    passband(xs, ys, np.zeros(4), np.zeros(4), course.distance, occupied, *map_args)
    plan_clear(center[:, 0].copy(), center[:, 1].copy(), np.zeros(4),
               course.distance, occupied, *map_args, .166, .158)
    checked_prefix(center,np.zeros(4),0,course.distance,occupied,*map_args)
    path_seconds(np.full(10,.1),np.full(11,4.),3.)
    refine_offsets(np.zeros(4),np.full(4,-.2),np.full(4,.2),np.zeros(4),0.)
    heading = np.zeros(len(center))
    clearance_profile(center,np.zeros(len(center)),np.ones(len(center)),course.wall_field,occupied,
                      *map_args,course.half_length,course.half_width,course.pullaway_nose,1.35,3.)
    forward_recovery(center[0],0.,center,heading,course.wall_field,occupied,*map_args,
                     course.half_length,course.half_width,course.pullaway_nose,1.25)
