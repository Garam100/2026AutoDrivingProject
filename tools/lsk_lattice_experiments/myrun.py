#!/usr/bin/env python3
"""Evaluation-style run: simulator + race_manager (unmodified) + lattice_pp.

usage: myrun.py NAME --seed S --obs N [--pose pf|gt] [--laps 10] [--timeout 180] [-p name:=value ...]
Stops at --laps laps, first collision, a 15 s standstill, or --timeout (wall clock, like the 3 min rule).
Writes results/NAME/summary.json and keeps the race_manager log.
"""
import argparse, glob, json, math, os, signal, subprocess, sys, time

ap = argparse.ArgumentParser()
ap.add_argument('name'); ap.add_argument('--seed', type=int, required=True); ap.add_argument('--obs', type=int, default=4)
ap.add_argument('--pose', default='pf'); ap.add_argument('--laps', type=int, default=10)
ap.add_argument('--timeout', type=float, default=180.); ap.add_argument('--map', default='berlin')
ap.add_argument('-p', action='append', default=[])
ap.add_argument('--pfeval', action='store_true')
a = ap.parse_args()
ROOT = '/home/misys/shared_dir/claude_work/lattice_pp'
OUT = os.path.join(ROOT, 'results', a.name); os.makedirs(OUT, exist_ok=True)
WS = '/home/misys/forza_ws/race_stack'
MAPS = WS + '/stack_master/maps/' + a.map
procs = []


def launch(tag, cmd, env=None):
    f = open(os.path.join(OUT, tag + '.log'), 'w')
    p = subprocess.Popen(cmd, cwd=WS, stdout=f, stderr=subprocess.STDOUT, start_new_session=True, env=env)
    procs.append(p); return p


def cleanup():
    for p in reversed(procs):
        try: os.killpg(p.pid, signal.SIGINT)
        except Exception: pass
    time.sleep(4)
    for p in reversed(procs):
        try: os.killpg(p.pid, signal.SIGKILL)
        except Exception: pass
    subprocess.run("pkill -f 'ros2 launch|gym_bridge|particle_filter|ekf_node|frenet_odom|global_traj|speed_scaler|lattice_pp.py|obstacle_spawner|scorer|map_server|global_parameter|lifecycle_manager|initpose.py|pf_eval.py|odom_eval.py|scan_eval.py' ", shell=True)
    time.sleep(1)
    subprocess.run('rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*', shell=True)


signal.signal(signal.SIGTERM, lambda *_: (cleanup(), sys.exit(1)))
NODISP = {k: v for k, v in os.environ.items() if k not in ('DISPLAY', 'WAYLAND_DISPLAY')}
subprocess.run(['bash', ROOT + '/rviz_keep.sh'])
summary = {'name': a.name, 'seed': a.seed, 'obs': a.obs, 'pose': a.pose, 'params': a.p}
try:
    if a.pose == 'gt':
        launch('base', ['ros2', 'launch', '/home/misys/shared_dir/pp_speed14_20261101/lowload/base_launch.xml',
                        f'map_name:={a.map}', 'pose_source:=gt', 'headless:=true'], env=NODISP)
    else:
        launch('base', ['ros2', 'launch', 'stack_master', 'base_system_launch.xml', f'map_name:={a.map}', 'pose_source:=pf'], env=NODISP)
    time.sleep(14)
    # place the car on the raceline start, as the race manager instructions do
    launch('initpose', ['python3', ROOT + '/initpose.py', MAPS + '/global_waypoints.json'])
    time.sleep(4)
    logdir = os.path.join(OUT, 'race')
    launch('race', ['ros2', 'launch', 'race_manager', 'race_manager_launch.xml', f'map_name:={a.map}', f'seed:={a.seed}',
                    f'num_obstacles:={a.obs}', f'log_dir:={logdir}', 'plot:=false'])
    # wait until the spawner has placed the first layout (candidate generation takes seconds)
    t_wait = time.monotonic()
    while time.monotonic() - t_wait < 60:
        time.sleep(0.5)
        try:
            if 'lap 0 [' in open(os.path.join(OUT, 'race.log')).read(): break
        except Exception: pass
    time.sleep(1.0)
    # second initial-pose message after the race manager is up (the localisation may start late)
    subprocess.run(['python3', ROOT + '/initpose.py', MAPS + '/global_waypoints.json'], cwd=WS,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
    time.sleep(1.0)
    node = ['python3', os.environ.get('LATTICE_FILE', ROOT + '/lattice_pp.py'), '--ros-args', '-p', f'waypoints_file:={MAPS}/global_waypoints.json',
            '-p', f'pose_source:={a.pose}']
    for kv in a.p: node += ['-p', kv]
    if a.pfeval:
        launch('pfeval', ['python3', ROOT + '/pf_eval.py']); launch('odomeval', ['python3', ROOT + '/odom_eval.py']); launch('scaneval', ['python3', ROOT + '/scan_eval.py'])
    launch('lattice', node, env=dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1'))
    t0 = time.monotonic(); last = None; status = 'timeout'
    while time.monotonic() - t0 < a.timeout + 20:
        time.sleep(1.0)
        logs = sorted(glob.glob(logdir + '/race_result_*.json'))
        if not logs: continue
        try: last = json.load(open(logs[-1]))
        except Exception: continue
        if last['collisions']['total'] > 0: status = 'collision'; break
        if last['laps_completed'] >= a.laps: status = 'laps_done'; break
    summary['status'] = status; summary['race'] = last
finally:
    cleanup()
laps = (summary.get('race') or {}).get('laps', [])
clean = []
for l in laps:
    if l['total'] or l['partial']: break
    clean.append(l['time'])
summary['clean_laps'] = len(clean); summary['lap_times'] = [l['time'] for l in laps]
summary['best_clean'] = min(clean) if clean else None
summary['mean_clean'] = round(sum(clean) / len(clean), 3) if clean else None
json.dump(summary, open(os.path.join(OUT, 'summary.json'), 'w'), indent=1)
print(f"{a.name} seed {a.seed} obs {a.obs} pose {a.pose}: {summary['status']} clean_laps {len(clean)} "
      f"laps {summary['lap_times']} best {summary['best_clean']} mean {summary['mean_clean']}")
