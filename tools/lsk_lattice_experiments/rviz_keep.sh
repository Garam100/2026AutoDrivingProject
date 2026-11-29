#!/bin/bash
# rviz_keep.sh : start one persistent rviz (if not already running) that survives simulator restarts
[ -n "$NO_RVIZ" ] && exit 0   # benchmarks with a busy host: no rviz
if pgrep -f 'rviz2 .*rviz_light.rviz.*__node:=rviz_keep' >/dev/null; then exit 0; fi
cd /home/misys/forza_ws/race_stack
source /opt/ros/humble/setup.bash; source install/setup.bash
export DISPLAY=${DISPLAY:-:0}
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/misys/shared_dir/claude_work/lattice_pp/rviz_udp.xml
setsid nohup rviz2 -d /home/misys/shared_dir/claude_work/lattice_pp/rviz_light.rviz --ros-args -r __node:=rviz_keep \
  > /tmp/rviz_keep.log 2>&1 < /dev/null &
echo started
