#!/bin/bash
cd /home/misys/forza_ws/race_stack
source /opt/ros/humble/setup.bash; source .activate_forza.sh >/dev/null; source install/setup.bash
L=/home/misys/shared_dir/claude_work/lattice_pp
setsid ros2 launch /home/misys/shared_dir/pp_speed14_20261101/lowload/base_launch.xml map_name:=berlin pose_source:=gt headless:=true > /tmp/probe_base.log 2>&1 &
BP=$!
sleep 14
python3 $L/initpose.py /home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json
sleep 3
python3 $L/probe.py
kill -INT -$BP 2>/dev/null; sleep 4; kill -9 -$BP 2>/dev/null
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
