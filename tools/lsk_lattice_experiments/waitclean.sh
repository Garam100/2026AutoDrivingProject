#!/bin/bash
# wait up to 40 s for a previous run to finish its cleanup, then force-kill leftovers
for i in $(seq 1 40); do pgrep -f 'myrun.py' >/dev/null || break; sleep 1; done
pkill -9 -f 'myrun.py' 2>/dev/null
pkill -f 'ros2 launch|gym_bridge|particle_filter|ekf_node|frenet_odom|global_traj|speed_scaler|lattice_pp|lattice_v|obstacle_spawner|scorer|map_server|global_parameter|lifecycle_manager|pf_eval.py|odom_eval.py|scan_eval.py' 2>/dev/null
sleep 2
pgrep -af 'myrun.py|gym_bridge|lattice' || echo clean
