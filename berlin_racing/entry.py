"""Run the Berlin nodes, one process each, or only the nodes selected with --node in one process."""
import argparse
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

from . import controller, planner
from .motion import Course
from .perception import ObstacleTracker


# run_separately 함수는 이석규 담당
def run_separately():
    """Start this program once per node and wait. In one process the three nodes share one executor
    thread: each plan (17-35 ms, ten a second) holds back the controller's 20 ms tick, the command
    interval reached 40-90 ms (p95 37-72 ms against 20 ms with one process per node) and the car spun
    in a slalom where the gaps piled up (results f55_b, f55_c against u55_*)."""
    children = [subprocess.Popen([sys.executable, sys.argv[0], '--node', role, *sys.argv[1:]])
                for role in ('tracker', 'planner', 'controller')]
    stopping = []
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stopping.append(True))
    try:
        while not stopping and all(child.poll() is None for child in children):
            time.sleep(.2)
    finally:  # one node gone or a stop request: the others stop too, each printing its summary
        for child in children:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
        for child in children:
            child.wait()


# main 함수는 Kimwoo666 담당 (수정: 이석규)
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
    if args.node is None:  # all three nodes: one process each; a --node list still shares one process
        return run_separately()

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
        print('predictor_ready', ','.join(nodes), flush=True)
        while rclpy.ok() and not stopping:
            executor.spin_once(timeout_sec=.10)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if 'tracker' in nodes:
            tracker = nodes['tracker']
            print('aligned_scan_frames', tracker.closer_pf_scan_pairs,
                  'detector_augmented_frames', tracker.detector_paths, flush=True)
        if 'planner' in nodes:
            local = nodes['planner']
            print('wall_pulls', local.wall_pulls, flush=True)  # 수정: 이석규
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
