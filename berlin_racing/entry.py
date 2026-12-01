"""Run all Berlin nodes together, or select only the nodes owned by this team."""
import argparse
import gc
import time
from pathlib import Path
import signal

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

from . import controller, planner
from .motion import Course
from .perception import ObstacleTracker


# main 함수는 Kimwoo666 담당
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('map_directory', type=Path)
    parser.add_argument('--node', choices=('tracker', 'planner', 'controller'), action='append')
    parser.add_argument('--team-obstacles', action='store_true',
                        help='Use the team tracker on /perception/obstacles')
    args = parser.parse_args(remove_ros_args()[1:])
    roles = set(args.node or ('tracker', 'planner', 'controller'))
    if 'tracker' in roles and args.team_obstacles:
        parser.error('--team-obstacles requires running without our tracker')

    course = Course(args.map_directory)
    if 'planner' in roles:
        planner.warmup(course)
    if 'controller' in roles:
        controller.warmup(course)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodes = {}
    executor = SingleThreadedExecutor()
    stopping = False

    # request_stop 함수는 Kimwoo666 담당
    def request_stop(*_):
        nonlocal stopping
        stopping = True

    gc_began = 0.
    gc_pauses = []
    # time_collection 함수는 Kimwoo666 담당
    def time_collection(phase, info):
        nonlocal gc_began
        stamp = time.monotonic()
        if phase == 'start':
            gc_began = stamp
        elif gc_began and stamp-gc_began > .02:
            gc_pauses.append((round(gc_began,4),round(1000*(stamp-gc_began),2),info['generation']))

    gc.callbacks.append(time_collection)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        if 'tracker' in roles:
            nodes['tracker'] = ObstacleTracker(course)
        if 'planner' in roles:
            nodes['planner'] = planner.LocalPlanner(course, args.team_obstacles)
        if 'controller' in roles:
            nodes['controller'] = controller.RaceController(course, args.team_obstacles)
        for node in nodes.values():
            executor.add_node(node)
            print('drive_input_topics', node.get_name(), sorted(sub.topic_name for sub in node.subscriptions), flush=True)
        print('predictor_ready', ','.join(nodes), flush=True)
        while rclpy.ok() and not stopping:
            executor.spin_once(timeout_sec=.10)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        gc.callbacks.remove(time_collection)
        print('gc_pauses_over_20ms',gc_pauses,flush=True)
        if 'tracker' in nodes:
            tracker = nodes['tracker']
            print('aligned_scan_frames', tracker.closer_pf_scan_pairs, flush=True)
        if 'planner' in nodes:
            local = nodes['planner']
            print('obstacle_event_replans',local.event_replans,local.event_examples,flush=True)
            print('early_narrow_paths',local.early_narrow_paths, 'preview_brakes',
                  local.pending_narrow_brakes,'passage_probes',local.passage_probes,flush=True)
            print('plan_failures', local.plan_failures, 'verified_route_holds',
                  local.verified_route_holds, 'recovery_plans', local.recovery_plans, flush=True)
        if 'controller' in nodes:
            drive = nodes['controller']
            ticks = np.asarray(drive.tick_timings)
            if len(ticks) > 1:
                intervals = np.diff(ticks[:,0])
                print('command_interval_ms_p95_p99_max',
                      (1000.*np.percentile(intervals,[95,99,100])).round(3).tolist(), flush=True)
        executor.shutdown()
        for node in nodes.values():
            node.destroy_node()
        rclpy.try_shutdown()
