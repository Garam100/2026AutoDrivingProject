"""Predictive Pure Pursuit, speed control and clearance checks."""
from collections import deque
import math
import time

from ackermann_msgs.msg import AckermannDriveStamped
from f110_gym.envs.dynamic_models import pid, steering_constraint, vehicle_dynamics_st
from f110_msgs.msg import WpntArray
from numba import njit
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .motion import MotionNode, odometry
from .obstacles import ObstacleInput
from .topics import PATH_TOPIC


WHEELBASE = .3302
FORECAST_STEP = .01
# The stock gym applies a new steering command after two simulation steps.
STEERING_BUFFER_STEPS = 2


# vehicle_state 함수는 Kimwoo666 담당
@njit(cache=True)
def vehicle_state(x, y, yaw, speed, rate, steer, vehicle, observed_slip=np.nan):
    front = vehicle[1]*vehicle[4]
    rear = vehicle[2]*vehicle[3]
    beta = (front*steer-speed*rate*WHEELBASE/9.81)/(front+rear)
    if math.isfinite(observed_slip):
        beta = .35*beta+.65*observed_slip
    return np.array([x, y, steer, speed, yaw, rate, min(max(beta, -.18), .18)])


# estimate_slip 함수는 Kimwoo666 담당
def estimate_slip(previous, speed, yaw_rate, steer, accel, dt, vehicle):
    # Integrate the simulator's single-track slip equation using sensor twist.
    mu, cf, cr, lf, lr, height = vehicle[:6]
    accel = np.clip(accel,-vehicle[13],vehicle[13])
    front, rear = cf*(9.81*lr-accel*height), cr*(9.81*lf+accel*height)
    scale = mu/((lf+lr)*speed)
    damping = scale*(front+rear)
    forcing = (scale*(lr*rear-lf*front)/speed-1.)*yaw_rate+scale*front*steer
    gain = -math.expm1(-damping*dt)
    return float(np.clip(previous+gain*(forcing/damping-previous),-.25,.25))


# vehicle_step 함수는 Kimwoo666 담당
@njit(cache=True)
def vehicle_step(state, steer, speed, vehicle, dt):
    max_steer_rate, max_accel = vehicle[11], vehicle[13]
    acceleration, steer_rate = pid(speed, steer, state[3], state[2], max_steer_rate,
                                   max_accel, vehicle[15], vehicle[14])
    inputs = np.array([steer_rate, acceleration])
    first = vehicle_dynamics_st(state, inputs, *vehicle)
    second = vehicle_dynamics_st(state+dt*.5*first, inputs, *vehicle)
    third = vehicle_dynamics_st(state+dt*.5*second, inputs, *vehicle)
    fourth = vehicle_dynamics_st(state+dt*third, inputs, *vehicle)
    updated = state+(dt/6.)*(first+2.*second+2.*third+fourth)
    updated[3] = max(updated[3], 0.)
    return updated


# steer_actuator_step 함수는 Kimwoo666 담당
@njit(cache=True)
def steer_actuator_step(angle, desired, minimum, maximum, min_rate, max_rate):
    error = desired-angle
    if abs(error) <= 1.e-4:
        return angle
    rate = math.copysign(max_rate, error)
    dt = FORECAST_STEP
    a = steering_constraint(angle, rate, minimum, maximum, min_rate, max_rate)
    b = steering_constraint(angle+dt*.5*a, rate, minimum, maximum, min_rate, max_rate)
    c = steering_constraint(angle+dt*.5*b, rate, minimum, maximum, min_rate, max_rate)
    d = steering_constraint(angle+dt*c, rate, minimum, maximum, min_rate, max_rate)
    return angle+(dt/6.)*(a+2.*b+2.*c+d)


# forecast_step 함수는 Kimwoo666 담당
@njit(cache=True)
def forecast_step(state, previous_steer, requested_steer, speed, vehicle, step):
    steer = previous_steer if step < STEERING_BUFFER_STEPS else requested_steer
    return vehicle_step(state, steer, speed, vehicle, FORECAST_STEP)


# predicted_lateral_load 함수는 Kimwoo666 담당
@njit(cache=True)
def predicted_lateral_load(state, preceding, next_speed, next_steer, vehicle, prior_steer):
    peak = abs(state[3]*state[5])
    for step in range(27):
        speed = preceding if step < STEERING_BUFFER_STEPS else next_speed
        following = forecast_step(state, prior_steer, next_steer, speed, vehicle, step)
        yaw = .5*(state[4]+following[4])
        side_before = state[3]*math.sin(state[4]+state[6]-yaw)
        side_after = following[3]*math.sin(following[4]+following[6]-yaw)
        peak = max(peak, abs(side_after-side_before)/FORECAST_STEP)
        state = following
    return peak


# braking_reserve_limit 함수는 Kimwoo666 담당
@njit(cache=True)
def braking_reserve_limit(speed, travel, curvature, vehicle):
    grip = .98*vehicle[0]*9.81
    lateral = math.sqrt(max(grip**2-4.4**2,0.))
    limit = np.inf
    horizon = .43*speed+.24
    for k in range(2,len(travel)-2):
        if travel[k] > horizon:
            break
        bend = 0.
        for j in range(k-2,k+3):
            bend += abs(curvature[j])*.2
        if bend < .08:
            continue
        velocity_squared = lateral/bend
        limit = min(limit, math.sqrt(velocity_squared+2.*2.7*travel[k]))
    gain = 10.*vehicle[13]/(-vehicle[14])
    return max(limit,speed-2.2/gain)


# turn_brake_target 함수는 Kimwoo666 담당
@njit(cache=True)
def turn_brake_target(speed, request, rate, vehicle):
    grip = vehicle[0]*9.81
    lateral = speed*abs(rate)
    if lateral < .58*grip or request >= speed:
        return request
    longitudinal = math.sqrt(max((.94*grip)**2-lateral**2,0.))
    braking = min(5.8,max(1.8,longitudinal))
    gain = 10.*vehicle[13]/(-vehicle[14])
    return max(request,speed-braking/gain)


# follows_speed_profile 함수는 Kimwoo666 담당
@njit(cache=True)
def follows_speed_profile(speed, preceding, command, arc, limits, curvature_limit, vehicle):
    progress = 0.
    dt = .02
    initial_limit = min(limits[0], curvature_limit)
    excess = max(speed-initial_limit, 0.)
    for step in range(13):
        target = preceding if step == 0 else command
        acceleration, _ = pid(target, 0., speed, 0., vehicle[11],
                              vehicle[13], vehicle[15], vehicle[14])
        acceleration = min(max(acceleration, -vehicle[13]), vehicle[13])
        if speed > vehicle[12]:
            acceleration = min(acceleration, vehicle[13]*vehicle[12]/speed)
        following = max(speed+dt*acceleration, 0.)
        progress += .5*dt*(speed+following)
        if progress > arc[-1]:
            return False
        limit = min(np.interp(progress, arc, limits), curvature_limit)
        tolerance = .06+excess*math.exp(-3.5*dt*(step+1))
        if following > limit+tolerance:
            return False
        speed = following
    return True


# speed_command 함수는 Kimwoo666 담당
@njit(cache=True)
def speed_command(speed, preceding, original, arc, limits, curvature_limit, vehicle):
    # The speed command drives a proportional actuator, so it need not equal
    # the velocity limit at the next position. Only the predicted velocity may
    # approach that limit.
    low, high = original, min(vehicle[15], original+1.0)
    for _ in range(6):
        candidate = .5*(low+high)
        if follows_speed_profile(speed, preceding, candidate, arc, limits, curvature_limit,
                                 vehicle):
            low = candidate
        else:
            high = candidate
    return low


# tracking_error 함수는 Kimwoo666 담당
@njit(cache=True)
def tracking_error(state, path, headings):
    best_distance = np.inf
    best_heading = 0.
    x, y = state[0], state[1]
    for i in range(len(path)-1):
        a, b = path[i], path[i+1]
        dx, dy = b[0]-a[0], b[1]-a[1]
        fraction = ((x-a[0])*dx+(y-a[1])*dy)/max(dx*dx+dy*dy, 1.e-8)
        fraction = min(max(fraction, 0.), 1.)
        error = (x-a[0]-fraction*dx)**2 + (y-a[1]-fraction*dy)**2
        if error < best_distance:
            best_distance = error
            yaw = headings[i]+fraction*(headings[i+1]-headings[i])
            best_heading = (state[4]-yaw+np.pi) % (2*np.pi)-np.pi
    return best_distance+.19*best_heading**2


# continuing_steer 함수는 Kimwoo666 담당
@njit(cache=True)
def continuing_steer(state, path, arc, previous, vehicle):
    x, y, _, speed, yaw, _, _ = state
    nearest = 0
    minimum = np.inf
    for i in range(len(path)):
        squared = (path[i,0]-x)**2+(path[i,1]-y)**2
        if squared < minimum:
            nearest, minimum = i, squared
    look = max(.56, .34+.22*speed)
    target = arc[nearest]+look
    dx = np.interp(target, arc, path[:,0])-x
    dy = np.interp(target, arc, path[:,1])-y
    lateral = -math.sin(yaw)*dx+math.cos(yaw)*dy
    angle = math.atan(2.*WHEELBASE*lateral/max(dx*dx+dy*dy, .12))
    angle *= min(1.+speed/10., 1.25)
    cap = min(vehicle[9], math.atan(WHEELBASE*10.4*(1.+.008*speed**2)/max(speed**2,.5)))
    low = max(-cap, min(previous, cap)-.12)
    high = min(cap, max(previous,-cap)+.12)
    return min(max(angle, low), high)


# tracking_steer 함수는 Kimwoo666 담당
@njit(cache=True)
def tracking_steer(state, first, low, high, requested, path, headings, vehicle, prior_steer):
    value = np.inf
    chosen = first
    arc = np.zeros(len(path))
    for i in range(1,len(path)):
        arc[i] = arc[i-1]+math.hypot(path[i,0]-path[i-1,0], path[i,1]-path[i-1,1])
    for i in range(10):
        steer = first if i == 0 else low+(high-low)*(i-1)/8.
        predicted = state.copy()
        active = steer
        delayed, pending = prior_steer, prior_steer
        cost = .12*(steer-first)**2
        for step in range(24):
            if step >= 9 and step % 5 == 4:
                active = continuing_steer(predicted, path, arc, active, vehicle)
            predicted = vehicle_step(predicted, delayed, requested, vehicle, FORECAST_STEP)
            delayed, pending = pending, active
            if step % 6 == 5:
                cost += tracking_error(predicted, path, headings)
        if cost < value:
            value, chosen = cost, steer
    return chosen


# footprint_margin 함수는 Kimwoo666 담당 (수정: 이석규)
@njit(cache=True)
def footprint_margin(state, wall_distance, origin, resolution, occupied, interpolate=False):
    margin = np.inf
    x, y, yaw = state[0], state[1], state[4]
    c, s = math.cos(yaw), math.sin(yaw)
    # Front edge as in the simulator's collision check: laser (.27 m) + (lf+lr)/2 (.165 m).
    for forward in (-.29, .0725, .435):
        for lateral in (-.102, .102):
            px, py = x+forward*c-lateral*s, y+forward*s+lateral*c
            j = int(math.floor((px-origin[0])/resolution))
            i = int(math.floor((py-origin[1])/resolution))
            if i < 0 or j < 0 or i >= wall_distance.shape[0] or j >= wall_distance.shape[1]:
                return np.nan
            if interpolate:
                gx = (px-origin[0])/resolution-.5
                gy = (py-origin[1])/resolution-.5
                j, i = math.floor(gx), math.floor(gy)
                if i < 0 or j < 0 or i+1 >= wall_distance.shape[0] or j+1 >= wall_distance.shape[1]:
                    return np.nan
                fx, fy = gx-j, gy-i
                low = (1.-fx)*wall_distance[i,j]+fx*wall_distance[i,j+1]
                high = (1.-fx)*wall_distance[i+1,j]+fx*wall_distance[i+1,j+1]
                margin = min(margin, (1.-fy)*low+fy*high)
            else:
                margin = min(margin, wall_distance[i,j])
    for obstacle in occupied:
        dx, dy = obstacle[0]-x, obstacle[1]-y
        if dx*dx+dy*dy > 3.:
            continue
        along = c*dx+s*dy
        a = max(along-.435, -.29-along)
        b = abs(-s*dx+c*dy)-.102
        distance_to_body = math.hypot(max(a,0.), max(b,0.)) + min(max(a,b),0.)
        margin = min(margin, distance_to_body-obstacle[2]+.042)
    return margin


# body_forecast 함수는 Kimwoo666 담당
@njit(cache=True)
def body_forecast(x, y, yaw, speed, rate, steering, next_steering, next_speed,
                  wall_distance, origin, resolution, occupied, vehicle, actual_steer, slip=np.nan,
                  interpolate=False):
    margin = np.inf
    state = vehicle_state(x, y, yaw, speed, rate, actual_steer, vehicle, slip)
    for step in range(27):
        state = forecast_step(state, steering, next_steering, next_speed, vehicle, step)
        if step % 3 == 2:
            clearance = footprint_margin(state,wall_distance,origin,resolution,occupied,interpolate)
            if math.isnan(clearance):
                return 0.
            margin = min(margin,clearance)
    return margin


# command_motion 함수는 Kimwoo666 담당
@njit(cache=True)
def command_motion(state, previous_steer, previous_speed, steering, speed,
                   path, arc, headings, profile, wall_distance, origin, resolution, occupied, vehicle):
    active = steering
    delayed = pending = previous_steer
    margin = np.inf
    progress = error = load = overspeed = 0.
    starting_excess = max(state[3]-profile[0],0.)
    for step in range(30):
        if step >= 11 and step%4 == 3:
            active = continuing_steer(state,path,arc,active,vehicle)
        next_state = vehicle_step(state,delayed,previous_speed if step == 0 else speed,
                                  vehicle,FORECAST_STEP)
        progress += .5*FORECAST_STEP*(state[3]+next_state[3])
        state = next_state
        delayed,pending = pending,active
        if step%3 == 2:
            clearance = footprint_margin(state,wall_distance,origin,resolution,occupied)
            if math.isnan(clearance):
                return 0.,np.inf,np.inf,np.inf,0.
            margin = min(margin,clearance)
            load = max(load,state[3]*abs(state[5]))
            cap = np.interp(progress,arc,profile)+.30+starting_excess*math.exp(-.04*(step+1))
            overspeed = max(overspeed,state[3]-cap)
        if step%6 == 5:
            error += tracking_error(state,path,headings)
    return margin,error,load,overspeed,progress


# paired_command 함수는 Kimwoo666 담당
@njit(cache=True)
def paired_command(state, previous_steer, previous_speed, steering, requested, fastest,
                   minimum_steer, maximum_steer, room, path, arc, headings, profile,
                   wall_distance, origin, resolution, occupied, vehicle):
    scene = path,arc,headings,profile,wall_distance,origin,resolution,occupied,vehicle
    baseline = command_motion(state,previous_steer,previous_speed,steering,requested,*scene)
    minimum_room = max(.10,min(.15,room-.035))
    limit_load = max(.97*vehicle[0]*9.81,min(1.10*vehicle[0]*9.81,baseline[2]))
    best_steer, best_speed = steering, requested
    best_progress = baseline[4]+.016
    if baseline[0] < minimum_room and room < .17:
        best_progress = baseline[4]-.18
    coasting = max(0.,state[3]-2.0*(-vehicle[14])/(10.*vehicle[13]))
    for speed in (requested,.5*(requested+fastest),fastest,min(requested,coasting),
                  min(fastest,max(requested,coasting))):
        for angle in (steering,.5*(minimum_steer+steering),.5*(maximum_steer+steering),
                      minimum_steer,maximum_steer):
            if abs(speed-requested)<.015 and abs(angle-steering)<.012:
                continue
            distance,error,load,overspeed,progress = command_motion(
                state,previous_steer,previous_speed,angle,speed,*scene
            )
            progress -= .20*error+.12*abs(angle-steering)
            if (distance >= minimum_room and error <= baseline[1]+.025 and load <= limit_load
                    and overspeed <= baseline[3]+.04 and progress > best_progress):
                best_steer,best_speed,best_progress = angle,speed,progress
    return best_steer,best_speed


# stable_braking 함수는 이석규 담당
def stable_braking(speed, vehicle):
    """Strongest braking (m/s^2, positive) at which the simulator's single-track model keeps a damped yaw
    response at this speed. Braking moves load from the rear to the front axle; the lateral dynamics
    (yaw rate, slip) stay stable while mu*L*F*R/v^2 > lf*F - lr*R with F = C_Sf*(g*lr + a*h) and
    R = C_Sr*(g*lf - a*h). Beyond that a car with turned wheels spins."""
    mu, cf, cr, lf, lr, height = vehicle[:6]
    def damped(braking):
        front, rear = cf*(9.81*lr+braking*height), cr*(9.81*lf-braking*height)
        return mu*(lf+lr)*front*rear/max(speed*speed, .01) > lf*front-lr*rear
    low, high = 0., vehicle[13]
    if damped(high):
        return high
    for _ in range(12):
        middle = .5*(low+high)
        if damped(middle):
            low = middle
        else:
            high = middle
    return low


# grip_speed_limit 함수는 이석규 담당
def grip_speed_limit(requested, speed, steering, dt, last_requested, mu, curvature, ahead, obstacle_distance,
                     vehicle=None):
    """Final speed cap from tyre grip, path curvature and an acceleration ramp.
    - Open bends use .95 of the grip; bends near the steering lock (curvature .85 -> 1.05 1/m)
      fall back to .58, leaving room to correct.
    - With no obstacle near the path ahead and below 6.5 m/s, open bends get up to .15 more grip share
      and a brief steering correction sharper than the road does not set the speed alone.
    - The ramp follows the measured speed (+1.9 m/s headroom, 9.5 m/s^2) so the simulator's
      proportional speed loop reaches full acceleration."""
    grip = mu*9.81
    road_curve = np.maximum(np.abs(curvature), .06)
    travel = ahead-ahead[0]
    brake_distance = np.maximum(travel-.13*speed, 0.)
    clear_ahead = float(np.min(obstacle_distance[travel <= 2.+.8*speed]))
    free = float(np.clip((clear_ahead-.6)/.6, 0., 1.)*np.clip(6.5-speed, 0., 1.))
    extra = .15*free
    share = (.95+extra-extra*np.clip((road_curve-.45)/.3, 0., 1.)
             -.37*np.clip((road_curve-.85)/.2, 0., 1.))
    # Brake into bends at 4.5 m/s^2 only when no tracked obstacle lies within 1.5 m of the next 10 m
    # of path; near obstacles keep 3 m/s^2, where faster entries ended in emergency stops (수정: 이석규).
    open_road = float(np.clip((float(np.min(obstacle_distance[travel <= 10.]))-1.)/.5, 0., 1.))
    entry_limit = math.sqrt(float(np.min(share*grip/road_curve + (6.+3.*open_road)*brake_distance)))
    steer_curve = max(abs(math.tan(steering))/WHEELBASE, .06)
    near_road = float(np.max(road_curve[travel <= max(.3*speed, .5)]))
    relief = 1.-.30*free
    steer_curve = max(.06, min(steer_curve, max(relief*steer_curve, 1.15*near_road)))
    turn_limit = math.sqrt((.95+extra-extra*min(max((steer_curve-.45)/.3, 0.), 1.)
                            -.37*min(max((steer_curve-.85)/.2, 0.), 1.))*grip/steer_curve)
    if vehicle is not None:
        # The steering angle of one tick must not become saturated braking with the wheels turned: the
        # steering cap slows the car only as fast as the yaw response stays damped, with a margin that
        # grows with speed (수정: 이석규).
        stable = stable_braking(speed, vehicle)
        allowed = max(1., stable-.3*(vehicle[13]-stable))
        turn_limit = max(turn_limit, speed-allowed*(-vehicle[14])/(10.*vehicle[13]))
    return min(requested, entry_limit, turn_limit, max(1., last_requested, speed+1.9)+9.5*dt)


# wall_pass_limit 함수는 이석규 담당
def wall_pass_limit(path, travel, distance, origin, resolution, cap=2.6, near=.40, horizon=6.):
    """Speed cap for path points that pass a wall closer than near (path centre to wall).
    The raceline keeps at least .44 m from every wall, so this only acts on avoidance paths that
    squeeze past a wall, where a few centimetres of pose error at 3.4-3.9 m/s touched the wall.
    Braking toward the cap assumes the original 3 m/s^2."""
    inside = travel <= horizon
    cells = np.rint((path[inside]-origin)/resolution-.5).astype(np.int64)
    cells[:, 0] = np.clip(cells[:, 0], 0, distance.shape[1]-1)
    cells[:, 1] = np.clip(cells[:, 1], 0, distance.shape[0]-1)
    close = distance[cells[:, 1], cells[:, 0]] < near
    if not close.any():
        return math.inf
    return float(np.min(np.sqrt(cap*cap + 6.*travel[inside][close])))


# sight_speed_limit 함수는 이석규 담당
def sight_speed_limit(path, travel, xy, yaw, speed, angle_min, angle_step, ranges,
                      decel=8., margin=.9, floor=2., obstacle_near=True):
    """Speed at which the car can still stop (decel m/s^2, margin m) inside the visible path.
    A path point counts as seen when the LiDAR ray toward it reaches at least .3 m short of it;
    the first point hidden behind a wall corner or an object ends the visible stretch.
    Points outside the scan's field of view count as hidden."""
    # Near an obstacle the horizon follows the current speed, so the command rises gradually there.
    # Elsewhere it covers the stopping distance of any speed this limit can allow (up to ~10.7 m/s).
    horizon = min(speed*speed/(2.*decel)+margin+.5, 8.) if obstacle_near else 8.
    inside = (travel > .4) & (travel <= horizon)  # points beside or behind the laser are not tested
    laser = xy + .27*np.array([math.cos(yaw), math.sin(yaw)])
    rel = path[inside]-laser
    distance = np.hypot(rel[:, 0], rel[:, 1])
    bearing = np.arctan2(rel[:, 1], rel[:, 0])-yaw
    bearing = (bearing+math.pi) % (2.*math.pi)-math.pi
    beam = np.rint((bearing-angle_min)/angle_step).astype(np.int64)
    in_view = (beam >= 0) & (beam < len(ranges))
    seen = np.zeros(len(beam), dtype=bool)
    seen[in_view] = ~(ranges[beam[in_view]] < distance[in_view]-.3)
    hidden = np.flatnonzero(~seen)
    sight = float(travel[inside][hidden[0]]) if hidden.size else horizon
    return max(floor, math.sqrt(max(2.*decel*(sight-margin), 0.)))


# forward_clear 함수는 Kimwoo666 담당 (nose 값 수정: 이석규)
@njit(cache=True)
def forward_clear(points, age, speed, rate, steering, next_steering, next_speed, vehicle, nose):
    """Check the near scan in its own frame while the vehicle starts moving."""
    revolved = rate*age
    x = speed*age*math.cos(revolved*.5)
    y = speed*age*math.sin(revolved*.5)
    clearance = np.empty(len(points))
    cosine, sine = math.cos(revolved), math.sin(revolved)
    for i in range(len(points)):
        dx, dy = points[i,0]-x, points[i,1]-y
        front = cosine*dx+sine*dy
        side = -sine*dx+cosine*dy
        gap = max(front-nose,-.29-front,abs(side)-.102)
        clearance[i] = min(.031,gap)
    step = .03
    for _ in range(9):
        acceleration,_ = pid(next_speed,next_steering,speed,steering,
                             vehicle[11],vehicle[13],vehicle[15],vehicle[14])
        control_step = step*vehicle[11]
        steering += min(max(next_steering-steering,-control_step),control_step)
        new_speed = max(0.,speed+step*min(max(acceleration,-vehicle[13]),vehicle[13]))
        new_rate = .35*rate + .65*new_speed*math.tan(steering)/WHEELBASE
        middle = revolved+.25*step*(rate+new_rate)
        x += .5*step*(speed+new_speed)*math.cos(middle)
        y += .5*step*(speed+new_speed)*math.sin(middle)
        revolved += .5*step*(rate+new_rate)
        speed,rate = new_speed,new_rate
        cosine,sine = math.cos(revolved),math.sin(revolved)
        for i in range(len(points)):
            dx,dy = points[i,0]-x,points[i,1]-y
            front = cosine*dx+sine*dy
            side = -sine*dx+cosine*dy
            if max(front-nose,-.29-front,abs(side)-.102) < clearance[i]-1.e-5:
                return False
    return True


# fused_speed 함수는 이석규 담당
def fused_speed(estimate, command, dt, vehicle):
    """Speed after dt under a speed command: the simulator's speed loop (the gains of its pid and its
    acceleration limits), written out so that no compiled function is first called while driving."""
    top, low, switch = vehicle[13], vehicle[14], vehicle[12]
    steps = max(1, int(round(dt/.01)))
    for _ in range(steps):
        scale = 10. if estimate > 0. else 2.
        gain = scale*top/vehicle[15] if command > estimate else scale*top/-low
        ceiling = top*switch/estimate if estimate > switch else top
        estimate = max(estimate+dt/steps*min(max(gain*(command-estimate), -top), ceiling), 0.)
    return estimate


class RaceController(MotionNode):
    # __init__ 함수는 Kimwoo666 담당 (수정: 이석규)
    def __init__(self, course, team_obstacles=False):
        super().__init__('berlin_controller', course)
        self.obstacle_input = ObstacleInput(self, course, team_obstacles)
        self.route = None
        self.route_received = 0.
        self.slip = 0.
        self.slip_updates = 0
        self.last_steer = self.last_requested = 0.
        self.last_tick = time.monotonic()
        self.last_scan = self.last_cloud = 0.
        self.last_clearance_brake = -math.inf
        self.scan_cloud = self.near_scan = self.scan_rays = None
        self.steering_commands = deque([(-math.inf, 0.)], maxlen=64)
        self.steer_history = deque(maxlen=32)  # (수정: 이석규) (command time, steering estimate) per tick
        self.rolled_updates = 0
        self.speed_estimate = None  # (수정: 이석규) observed_speed state
        self.speed_history = deque(maxlen=32)
        self.speed_stamp = 0.
        self.speed_misses = 0
        self.speed_moment = 0.
        self.actuator_stamp = None
        self.actuator_angle = 0.
        self.actuator_updates = 0
        self.actuator_differences = []
        self.paired_updates = self.predictive_steering_updates = self.profile_speed_updates = 0
        self.straight_speed_releases = self.restart_limits = self.clear_pullaways = 0
        self.standstill_steers = 0
        self.transient_turn_releases = self.close_pass_releases = self.turn_brake_limits = 0
        self.braking_reserve_updates = self.rotation_brake_updates = 0
        self.paired_runtime = []
        self.tick_timings = []
        self.drive = self.create_publisher(AckermannDriveStamped, '/drive', 5)
        self.create_subscription(LaserScan, '/scan', self.read_scan, qos_profile_sensor_data)
        self.create_subscription(WpntArray, PATH_TOPIC, self.read_path, qos_profile_sensor_data)
        self.create_timer(.02, self.tick)

    # read_path 함수는 Kimwoo666 담당
    def read_path(self, message):
        if len(message.wpnts) < 2:
            self.route = None
            return
        rows = np.array([(p.x_m,p.y_m,p.psi_rad,p.kappa_radpm,p.vx_mps) for p in message.wpnts])
        if not np.all(np.isfinite(rows)):
            self.route = None
            return
        self.route = (np.ascontiguousarray(rows[:, :2]), np.unwrap(rows[:, 2]),
                      np.ascontiguousarray(rows[:, 3]), np.maximum(rows[:, 4],0.))
        self.route_received = time.monotonic()

    # read_pose 함수는 Kimwoo666 담당
    def read_pose(self, message):
        xy, yaw, speed, rate, stamp, received = odometry(message)
        if self.pose is not None and speed > 1.8 and .005 <= stamp-self.pose[4] <= .075:
            dt = stamp-self.pose[4]
            angle = self.last_steer
            midpoint = stamp-.5*dt
            if self.actuator_stamp is not None and 0. <= midpoint-self.actuator_stamp < .10:
                angle = self.actuated_steer(self.actuator_stamp, midpoint, self.actuator_angle)
            accel = (speed-self.pose[2])/dt
            self.slip = estimate_slip(self.slip, .5*(speed+self.pose[2]),
                                      .5*(rate+self.pose[3]), angle, accel, dt, self.course.vehicle)
            self.slip_updates += 1
        elif self.pose is None or speed <= 1.8 or stamp < self.pose[4] or stamp-self.pose[4] > .075:
            self.slip = 0.
        self.pose = (xy, yaw, speed, rate, stamp, received)

    # rolled_state 함수는 이석규 담당
    def rolled_state(self, command_time, xy, yaw, speed, steer, slip):
        """Vehicle state at the command time for the steering forecast, from the simulator's vehicle model.
        The odometry is 50-90 ms old when it is used. predict_pose extrapolates the pose at a constant yaw
        rate, and yaw rate and slip stay those of the stamp, so a forecast started there corrects rotation
        that the steering sent since has already changed: in long bends the steering flipped between the
        candidates at ~3 Hz (lattice_pp/weave.py, loopsim.py). The stamped measurement is stepped through
        the model with the steering commands sent since, over the time predict_pose extrapolates and at
        the same speed; xy and yaw are the extrapolated pose plus the difference. None when the
        measurement is too old or the steering at its stamp is unknown."""
        raw_xy, raw_yaw, measured, rate, stamp, _ = self.pose
        age = command_time-stamp
        start = next(((moment, value) for moment, value in reversed(self.steer_history)
                      if moment <= stamp), None)
        if not .02 <= age <= .12 or start is None or stamp-start[0] > .06:
            return None
        # The yaw rate of an odometry message is 15 ms newer than its stamped pose (lattice_pp/odolag.py
        # against the simulator's true motion): the pose is first carried to that moment.
        lead = .015
        steps = int(round((min(age, .085)-lead)/FORECAST_STEP))
        if steps < 1:
            return None
        vehicle = self.course.vehicle
        middle = raw_yaw+rate*lead*.5
        # The model starts at the speed estimate of that moment (the odometry speed is ~100 ms old) and
        # follows the speed command like the car: braking and its load transfer are part of the roll.
        initial = next((value for at, value in reversed(self.speed_history) if at <= stamp+lead), speed)
        begin = raw_xy+initial*lead*np.array([math.cos(middle), math.sin(middle)])
        state = vehicle_state(begin[0], begin[1], raw_yaw+rate*lead, initial, rate,
                              self.actuated_steer(start[0], stamp+lead, start[1]), vehicle, slip)
        delay = STEERING_BUFFER_STEPS*FORECAST_STEP
        for step in range(steps):
            deadline = stamp+lead+step*FORECAST_STEP-delay
            target = next((value for moment, value in reversed(self.steering_commands)
                           if moment <= deadline), 0.)
            state = vehicle_step(state, float(target), float(self.last_requested), vehicle, FORECAST_STEP)
        span = lead+steps*FORECAST_STEP
        middle = raw_yaw+rate*span*.5
        state[:2] += xy-(raw_xy+measured*span*np.array([math.cos(middle), math.sin(middle)]))
        state[4] += yaw-(raw_yaw+rate*span)
        state[2], state[3] = steer, speed
        return state

    # actuated_steer 함수는 Kimwoo666 담당
    def actuated_steer(self, start, end, angle):
        elapsed = end-start
        steps = int(round(elapsed/FORECAST_STEP))
        if steps < 1:
            return angle
        if steps > 15:
            return self.last_steer
        delay = STEERING_BUFFER_STEPS*FORECAST_STEP
        bounds = self.course.vehicle[8:12]
        for step in range(1, steps+1):
            deadline = start+step*elapsed/steps-delay
            target = next((value for stamp, value in reversed(self.steering_commands)
                           if stamp <= deadline), 0.)
            angle = steer_actuator_step(angle, target, *bounds)
        return angle

    # read_scan 함수는 Kimwoo666 담당 (수정: 이석규)
    def read_scan(self, message):
        now = time.monotonic()
        self.last_scan = now
        stamp = message.header.stamp.sec+message.header.stamp.nanosec*1.e-9
        if self.actuator_stamp is not None and stamp > self.actuator_stamp:
            self.actuator_angle = self.actuated_steer(self.actuator_stamp, stamp,
                                                      self.actuator_angle)
            self.actuator_updates += 1
        elif self.actuator_stamp is not None and stamp < self.actuator_stamp:
            self.actuator_angle = self.last_steer
            self.actuator_updates = 0
        self.actuator_stamp = stamp
        if self.pose is None or now-self.last_cloud < .048:
            return
        self.last_cloud = now
        self.scan_rays = now, message.angle_min, message.angle_increment, np.asarray(message.ranges)
        scan_stamp = message.header.stamp.sec + message.header.stamp.nanosec*1.e-9
        depths = np.asarray(message.ranges)[::3]
        angles = message.angle_min+3.*message.angle_increment*np.arange(len(depths))
        valid = (.15 < depths) & (depths < 3.75) & (np.abs(angles)<2.1)
        points = np.column_stack((.27+depths[valid]*np.cos(angles[valid]),
                                 depths[valid]*np.sin(angles[valid])))
        outside = (np.abs(points[:,0])>.32) | (np.abs(points[:,1])>.12)
        self.scan_cloud = scan_stamp, points[outside]
        near = (.025 < depths) & (depths < 1.35) & (np.abs(angles)<2.1)
        self.near_scan = (scan_stamp,np.column_stack((
            .27+depths[near]*np.cos(angles[near]),depths[near]*np.sin(angles[near]))))

    # tick 함수는 Kimwoo666 담당 (수정: 이석규)
    # observed_speed 함수는 이석규 담당
    def observed_speed(self, measured, stamp):
        """Speed for this tick. The odometry speed (LiDAR speed through the EKF) is late, jumps between
        updates and at times reads 2-3 m/s low for a few updates, while the simulator's speed loop acts on
        command minus real speed. The estimate follows that speed loop under the command sent on the
        previous tick and is pulled toward each new odometry value, compared with the estimate of the
        moment that value describes; one update moves it by at most the weight x .5 m/s. It restarts from
        the odometry value after a gap of .5 s or when 25 updates in a row disagree by over 1.5 m/s."""
        estimate, moment = self.speed_estimate, time.time()
        elapsed = moment-self.speed_moment
        self.speed_moment = moment
        if estimate is None or not 0. <= elapsed < .5:
            estimate = measured
            self.speed_history.clear()
        else:
            estimate = fused_speed(estimate, self.last_requested, elapsed, self.course.vehicle)
            if stamp != self.speed_stamp:
                past = next((value for at, value in reversed(self.speed_history) if at <= stamp-0.08),
                            estimate)
                error = measured-past
                self.speed_misses = self.speed_misses+1 if abs(error) > 1.5 else 0
                if self.speed_misses >= 25:
                    estimate = measured
                    self.speed_history.clear()
                else:
                    estimate += 0.03*min(max(error, -.5), .5)
        self.speed_stamp = stamp
        self.speed_history.append((moment, estimate))
        self.speed_estimate = estimate
        return estimate

    def tick(self):
        now = time.monotonic()
        if self.pose is None or not self.last_scan:
            return
        dt = max(0., min(now-self.last_tick, .06))
        self.last_tick = now
        command_time = time.time() + .018
        xy, yaw, speed, yaw_rate, stamp, received = self.predict_pose(now, command_time)
        speed = self.observed_speed(speed, stamp)
        slip = self.slip if speed > 2.5 and 0. <= command_time-stamp < .095 else np.nan
        cmd = AckermannDriveStamped()
        cmd.header.frame_id = 'base_link'
        cmd.header.stamp = self.get_clock().now().to_msg()
        scene_obstacles = self.obstacle_input.current(now)
        if (self.route is not None and scene_obstacles is not None and now-self.route_received < .30
                and now-received < .22 and now-self.last_scan < .26):
            path, heading, curvature, target = self.route
            obstacles, occupied = scene_obstacles
            obstacle_distance = np.full(len(path), np.inf)
            if obstacles.size:
                relative = path[:,None,:]-obstacles[None,:,:2]
                obstacle_distance = np.min(np.linalg.norm(relative, axis=2), axis=1)
            closest = np.argmin(np.sum((path-xy)**2, axis=1))
            distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
            ahead = distance[closest:]
            nearby = float(np.min(obstacle_distance[closest:closest+14]))
            close_obstacle = np.clip((.90-nearby)/.55, 0., 1.)
            look = max(.56, .34 + (.265-.12*close_obstacle)*speed)
            target_distance = distance[closest] + look
            target_xy = np.array([np.interp(target_distance, distance, path[:, i])
                                  for i in range(2)])
            delta = target_xy - xy
            lateral = -math.sin(yaw)*delta[0] + math.cos(yaw)*delta[1]
            steer = math.atan(2.*WHEELBASE*lateral/max(np.dot(delta,delta), .12))
            steer *= min(1.+speed/10., 1.25)
            curve = float(np.interp(distance[closest]+.2*speed, distance, curvature))
            rate_error = speed*curve-yaw_rate
            excess = math.copysign(max(abs(rate_error)-.65, 0.), rate_error)
            steer += float(np.clip(.035*excess, -.10, .10))
            previous_steer = self.last_steer
            actual_steer = previous_steer
            if (self.actuator_updates >= 5 and self.actuator_stamp is not None
                    and 0. <= command_time-self.actuator_stamp < .09):
                estimate = self.actuated_steer(self.actuator_stamp, command_time,
                                               self.actuator_angle)
                if abs(estimate-previous_steer) < .115:
                    actual_steer = estimate
                    self.actuator_differences.append(abs(actual_steer-previous_steer))
            self.steer_history.append((command_time, actual_steer))  # (수정: 이석규)
            # The car must actually finish braking before large steering can be applied.
            steering_demand = np.clip(steer, -.414, .414)
            grip_angle = math.atan(WHEELBASE*10.4*(1.+.008*speed**2)/max(speed**2,.5))
            fast = np.clip((speed-4.25)/1.35,0.,1.)
            steering_cap = .414-fast*max(.414-grip_angle,0.)
            lateral_load = speed*abs(yaw_rate)/(self.course.vehicle[0]*9.81)
            feedback = fast*np.clip((lateral_load-.57)/.39,0.,1.)
            same_direction_cap = steering_cap*(1.-.30*feedback)
            left = same_direction_cap if yaw_rate > 0. else steering_cap
            right = same_direction_cap if yaw_rate < 0. else steering_cap
            prior = np.clip(previous_steer,-right,left)
            minimum_steer = max(-right,prior-.064)
            maximum_steer = min(left,prior+.064)
            steering = float(np.clip(steer, minimum_steer, maximum_steer))
            goal = float(np.interp(.22*speed, ahead-ahead[0], target[closest:]))
            # The wall-pass cap joins the speed goal before the steering is chosen: the steering forecast
            # and the clearance checks then see the braking it causes. Applied only at the end, a cap that
            # appeared at 5.6 m/s in a bend met a steering picked for constant speed and spun the car
            # (results r51c_s2059_o5, lattice_pp/loop59.py) (수정: 이석규).
            wall_limit = wall_pass_limit(path[closest:], ahead-ahead[0], self.course.distance,
                                         self.course.origin, self.course.resolution)
            goal = min(goal, wall_limit)
            route_yaw = float(np.interp(distance[closest]+.16, distance, heading))
            heading_error = abs(math.remainder(route_yaw-yaw, math.tau))
            normal = np.array([-math.sin(route_yaw), math.cos(route_yaw)])
            lateral_error = abs(np.dot(xy-path[closest], normal))
            alignment_limit = max(1.9, 11. - 19.*max(heading_error-.10, 0.)
                                  - 16.*max(lateral_error-.06, 0.))
            steer_for_speed = steering+fast*(steering_demand-steering)
            steering_curve = abs(math.tan(steer_for_speed))/WHEELBASE
            lateral_budget = 10.5+1.15*(1.-close_obstacle)
            original_limit = math.sqrt(lateral_budget/max(steering_curve,.05))
            if (speed > 4.25 and nearby > 1.25 and heading_error < .12
                    and lateral_error < .13 and now-self.last_clearance_brake > .24
                    and self.scan_cloud is not None
                    and 0. <= command_time-self.scan_cloud[0] <= .09):
                # An instantaneous correction can exceed the curvature of the road.
                # Keep the physical steering cap, and bound the speed release by
                # the upcoming bend and the rotation already measured on the car.
                preview = .27*speed
                if ahead[-1]-ahead[0] >= preview:
                    window = ahead-ahead[0] <= preview
                    path_curve = np.max(np.abs(curvature[closest:][window]))
                    if path_curve < .24:
                        measured = abs(yaw_rate)/speed
                        expected = 1.12*max(path_curve,measured)
                        steering_curve = max(.74*steering_curve,min(steering_curve,expected))
            turn_limit = math.sqrt(lateral_budget/max(steering_curve,.05))
            yaw_limit = max(2.4, 10.65/max(abs(yaw_rate), .3))
            if speed > 4.2 and yaw_limit < speed-.18:
                # A speed target below the current speed is strongly amplified
                # by the actuator. Leave grip for turning until clearance is checked.
                vehicle = self.course.vehicle
                grip = .96*vehicle[0]*9.81
                side = speed*abs(yaw_rate)
                available = min(4.4,max(1.9,math.sqrt(max(grip*grip-side*side,0.))))
                gain = 10.*vehicle[13]/(-vehicle[14])
                eased_limit = max(yaw_limit,speed-available/gain)
                self.rotation_brake_updates += eased_limit > yaw_limit+.05
                yaw_limit = eased_limit
            reserve = np.inf
            if speed > 5.4:
                reserve = braking_reserve_limit(speed,ahead-ahead[0],curvature[closest:],
                                               self.course.vehicle)
                turn_load = speed*abs(yaw_rate)
                grip = self.course.vehicle[0]*9.81
                if turn_load > .74*grip and steering*yaw_rate > 0.:
                    # Leave some tire capacity for braking while rotation builds.
                    gain = 10.*self.course.vehicle[13]/(-self.course.vehicle[14])
                    sustained_turn = .74*grip/abs(yaw_rate)
                    reserve = min(reserve,max(sustained_turn,speed-1.9/gain))
                if reserve < goal-.05:
                    self.braking_reserve_updates += 1
                goal = min(goal,reserve)
            requested = max(0., min(goal, alignment_limit, turn_limit, yaw_limit,
                                     speed+1.4+.55*(1.-close_obstacle)))
            nominal_speed = requested
            if (speed > 2.5 and heading_error < .22 and lateral_error < .22
                    and ahead[-1]-ahead[0] > .28*speed
                    and now-self.last_clearance_brake > .20):
                observed = vehicle_state(*xy, yaw, speed, yaw_rate, actual_steer,
                                         self.course.vehicle, slip)
                # The forecast starts from the state at the command time (수정: 이석규).
                rolled = self.rolled_state(command_time, xy, yaw, speed, actual_steer, slip)
                if rolled is not None:
                    observed = rolled
                    self.rolled_updates += 1
                end = min(len(path), closest+42)
                predictive = tracking_steer(
                    observed, steering, minimum_steer, maximum_steer, requested,
                    path[closest:end], heading[closest:end], self.course.vehicle, previous_steer
                )
                if abs(predictive-steering) > .004:
                    self.predictive_steering_updates += 1
                steering = predictive
            if (speed > 2.5 and nearby > .76 and heading_error < .15
                    and lateral_error < .16 and now-self.last_clearance_brake > .20
                    and ahead[-1]-ahead[0] > .31*speed and self.scan_cloud is not None
                    and 0. <= command_time-self.scan_cloud[0] <= .085):
                allowed_curve = max(steering_curve, abs(math.tan(steering))/WHEELBASE)
                curve_limit = math.sqrt(lateral_budget/max(allowed_curve, .05))
                modified = speed_command(speed, self.last_requested, requested,
                                         ahead-ahead[0], target[closest:],
                                         min(curve_limit, alignment_limit, yaw_limit),
                                         self.course.vehicle)
                modified = min(modified,reserve)
                if modified > requested+.015:
                    self.profile_speed_updates += 1
                requested = modified
            clear_pullaway = False
            if speed > 1.25:
                course = self.course
                state = (*xy, yaw, speed, yaw_rate, previous_steer)
                # Compare the projected body with recent returns in the car frame.
                # The same pose transform is applied to the body and these returns.
                fresh_scan = False
                if self.scan_cloud is not None:
                    scan_stamp, points = self.scan_cloud
                    age = command_time-scan_stamp
                    if 0. <= age <= .11:
                        fresh_scan = True
                        scan_yaw = yaw-yaw_rate*age
                        middle = .5*(scan_yaw+yaw)
                        scan_xy = xy-speed*age*np.array([math.cos(middle),math.sin(middle)])
                        cosine, sine = math.cos(scan_yaw), math.sin(scan_yaw)
                        projected = scan_xy + points @ np.array([[cosine,sine],[-sine,cosine]])
                        local = np.column_stack((projected,np.full(len(projected),.021)))
                        occupied = np.vstack((occupied,local))
                scene = course.distance, course.origin, course.resolution, occupied, course.vehicle
                room = body_forecast(*state, steering, requested, *scene, actual_steer, slip)
                # A steering correction is not necessarily sustained. Check the
                # predicted vehicle motion before raising this single speed limit.
                candidate = min(goal, alignment_limit, yaw_limit, requested+.65,
                                speed+1.4+.55*(1.-close_obstacle))
                close_pass = .55 < nearby <= .78 and speed < 4.7
                required_room = .148 if close_pass else .105
                if (fresh_scan and room >= required_room and turn_limit <= nominal_speed+.02
                        and now-self.last_clearance_brake > .20 and (nearby > .78 or close_pass)
                        and heading_error < .17 and lateral_error < .19
                        and candidate > requested+.10 and speed > 2.5):
                    vehicle = course.vehicle
                    current = vehicle_state(*state[:5], actual_steer, vehicle, slip)
                    load = predicted_lateral_load(current, self.last_requested, candidate,
                                                  steering, vehicle, previous_steer)
                    if load <= .96*vehicle[0]*9.81:
                        clearance = body_forecast(*state, steering, candidate, *scene, actual_steer, slip)
                        if clearance >= max(required_room,room-.045):
                            requested, room = candidate, clearance
                            self.transient_turn_releases += 1
                            self.close_pass_releases += close_pass
                if (fresh_scan and room >= .105 and speed > 4.5 and nearby > .68
                        and heading_error < .24 and lateral_error < .21
                        and now-self.last_clearance_brake > .17):
                    eased = min(reserve,goal+.12,turn_brake_target(speed,requested,yaw_rate,
                                                                  course.vehicle))
                    if eased > requested+.075:
                        clearance = body_forecast(*state,steering,eased,*scene,actual_steer,slip)
                        if clearance >= max(.105,room-.04):
                            room, requested = clearance, eased
                            self.turn_brake_limits += 1
                if (fresh_scan and speed > 2.5 and ahead[-1]-ahead[0] >= .43*speed
                        and heading_error < .24 and lateral_error < .19
                        and now-self.last_clearance_brake > .18):
                    vehicle = course.vehicle
                    fastest = max(requested,min(goal+.62,alignment_limit,yaw_limit,
                                                reserve,requested+.64,speed+1.95))
                    if fastest > requested+.19 or room < .17:
                        current = vehicle_state(*state[:5],actual_steer,vehicle,slip)
                        end = min(closest+60,len(path))
                        began = time.perf_counter()
                        angle, velocity = paired_command(
                            current,previous_steer,self.last_requested,steering,requested,fastest,
                            minimum_steer,maximum_steer,room,path[closest:end],distance[closest:end]-ahead[0],
                            heading[closest:end],target[closest:end],*scene
                        )
                        self.paired_runtime.append(time.perf_counter()-began)
                        if angle != steering or velocity != requested:
                            verified = body_forecast(*state,angle,velocity,*scene,actual_steer,slip)
                            if verified >= max(.10,min(.15,room-.035)):
                                steering,requested,room = angle,velocity,verified
                                self.paired_updates += 1
                if room < .06:
                    nominal_steer = steering
                    quality = room
                    for trial_speed in (requested, .70*requested, min(requested, 1.15), 0.):
                        for trial_steer in (nominal_steer, minimum_steer, maximum_steer):
                            clearance = body_forecast(*state, trial_steer, trial_speed, *scene,
                                                      actual_steer, slip)
                            value = clearance - .07*abs(trial_steer-nominal_steer)
                            if value > quality or (value == quality and trial_speed < requested):
                                steering, requested, quality = trial_steer, trial_speed, value
                        if quality >= .085:
                            break
            elif requested > 0.:
                measured = self.near_scan
                requested = 0.
                if measured is not None and 0. <= command_time-measured[0] <= .11:
                    course = self.course
                    points = measured[1]
                    age = command_time-measured[0]
                    state = vehicle_state(*xy,yaw,speed,yaw_rate,actual_steer,course.vehicle)
                    # Like the fast branch, check the body forecast against the raw near scan
                    # too, not only tracked obstacles (a close box can drop out of tracking).
                    cosine, sine = math.cos(yaw), math.sin(yaw)
                    near_world = xy + points @ np.array([[cosine,sine],[-sine,cosine]])
                    near_occupied = np.vstack((occupied,np.column_stack((near_world,np.full(len(near_world),.021)))))
                    geometry = course.distance,course.origin,course.resolution,near_occupied
                    room = footprint_margin(state,*geometry,True)
                    # Without reversing, a stopped car may only leave forward: allow the start to
                    # use up to 1.5 cm of its room, never going below the .030 m floor (수정: 이석규).
                    required = max(.030,min(.057,room-.015))
                    directions = (steering, .5*(steering+minimum_steer), .5*(steering+maximum_steer),
                                  minimum_steer, maximum_steer)
                    best_clearance, best_direction = -np.inf, steering
                    for candidate in (nominal_speed,min(nominal_speed,.90),min(nominal_speed,.52),
                                      min(nominal_speed,.28)):
                        for direction in directions:
                            if not forward_clear(points,age,speed,yaw_rate,actual_steer,
                                                 direction,candidate,course.vehicle,course.pullaway_nose):
                                continue
                            clearance = body_forecast(*xy,yaw,speed,yaw_rate,previous_steer,
                                                      direction,candidate,*geometry,
                                                 course.vehicle,actual_steer,np.nan,True)
                            if clearance >= required:
                                requested,steering = candidate,direction
                                break
                            if clearance > best_clearance:
                                best_clearance, best_direction = clearance, direction
                        if requested > 0.:
                            break
                    if requested == 0.:
                        # Stay stopped but turn the wheels toward the most room, so the
                        # rate-limited steering can reach an angle that passes the same check.
                        if abs(speed) < .15:  # never swing the wheels while still sliding
                            steering = best_direction
                        self.standstill_steers += 1  # no reversing: the evaluation forbids it
                if requested < nominal_speed-.03:
                    self.restart_limits += 1
                else:
                    clear_pullaway = self.last_scan > self.last_clearance_brake+.025
            if requested+.55 < nominal_speed:
                self.last_clearance_brake = now
            elif now-self.last_clearance_brake < .16:
                # Give a just-detected hazard time to remain clear across fresh scans.
                if clear_pullaway:
                    self.clear_pullaways += 1
                else:
                    requested = min(requested,max(speed-.65,.85))
            # Constrain the final command, including speed increases from the
            # predictive checks (grip_speed_limit).
            requested = grip_speed_limit(requested, speed, steering, dt, self.last_requested,
                                         self.course.vehicle[0], curvature[closest:], ahead,
                                         obstacle_distance[closest:], self.course.vehicle)
            if speed > 4.5 and now-self.last_clearance_brake > .16:
                # Outside clearance brakes the command slows the car no faster than its yaw can
                # follow: the simulator brakes at full force for any command .5 m/s under the
                # speed, and full braking above 5 m/s unloads the rear axle (수정: 이석규).
                vehicle = self.course.vehicle
                braking = min(vehicle[13], stable_braking(speed, vehicle)+1.5)
                requested = max(requested, speed-braking*(-vehicle[14])/(10.*vehicle[13]))
            if self.scan_rays is not None and now-self.scan_rays[0] < .15:
                travel = ahead-ahead[0]
                obstacle_near = bool(np.min(obstacle_distance[closest:][travel <= 8.]) < 1.2)
                requested = min(requested, sight_speed_limit(path[closest:], travel, xy, yaw,
                                                             speed, *self.scan_rays[1:],
                                                             obstacle_near=obstacle_near))
            requested = min(requested, wall_limit)  # the later stages may not lift the command above the cap
            self.last_steer = steering
            cmd.drive.steering_angle = steering
            cmd.drive.speed = requested
            if requested > original_limit+.01:
                self.straight_speed_releases += 1
        self.last_requested = cmd.drive.speed
        self.steering_commands.append((time.time(), cmd.drive.steering_angle))
        self.drive.publish(cmd)
        if len(self.tick_timings) < 10000:
            self.tick_timings.append((now,time.monotonic()-now,
                command_time-.018-stamp,now-received,speed,cmd.drive.speed))


# warmup 함수는 Kimwoo666 담당 (수정: 이석규)
def warmup(course):
    state = vehicle_state(0., 0., 0., 4., 0., 0., course.vehicle, 0.)
    path = np.column_stack((np.linspace(0., 3., 20), np.zeros(20)))
    steer_actuator_step(0., .08, *course.vehicle[8:12])
    vehicle_step(state, 0., 4., course.vehicle, FORECAST_STEP)  # rolled_state calls it directly (수정: 이석규)
    tracking_steer(state, 0., -.064, .064, 4., path, np.zeros(20), course.vehicle, 0.)
    forward_clear(np.zeros((0, 2)), .04, .2, 0., 0., 0., .5, course.vehicle,course.pullaway_nose)
    occupied = np.zeros((0, 3))
    body_forecast(0., 0., 0., 4., 0., 0., 0., 4., course.distance, course.origin,
                  course.resolution, occupied, course.vehicle, 0., 0.)
    speed_command(4., 4., 4., np.linspace(0., 3., 20), np.full(20, 5.),5., course.vehicle)
    predicted_lateral_load(state, 4., 4.5, .06, course.vehicle, 0.)
    turn_brake_target(7.5,6.5,1.3,course.vehicle)
    braking_reserve_limit(7.,np.arange(20)*.1,np.full(20,.15),course.vehicle)
    paired_command(state,0.,4.,0.,4.,4.5,-.06,.06,.2,path,np.linspace(0.,3.,20),
                   np.zeros(20),np.full(20,5.),course.distance,course.origin,
                   course.resolution,occupied,course.vehicle)
    # The standing start calls three of these with other argument lists. Compiled here, the first start
    # no longer blocks the executor: .7 s with a filled numba cache, 11 s with an empty one, after which
    # the car left the track (results f54_a) (수정: 이석규).
    still = vehicle_state(0., 0., 0., 0., 0., 0., course.vehicle)
    footprint_margin(still, course.distance, course.origin, course.resolution, occupied, True)
    body_forecast(0., 0., 0., 0., 0., 0., 0., .5, course.distance, course.origin,
                  course.resolution, occupied, course.vehicle, 0., np.nan, True)
