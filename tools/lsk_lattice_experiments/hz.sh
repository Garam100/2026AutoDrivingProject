#!/bin/bash
# hz.sh : publish rates of localisation topics while a run is live
source /opt/ros/humble/setup.bash
cd /home/misys/forza_ws/race_stack
source install/setup.bash
for t in /pf/viz/inferred_pose /early_fusion/odom /scan /car_state/odom_GT /odom; do
  echo "== $t"
  timeout 6 ros2 topic hz $t 2>&1 | grep -m2 'average\|min'
done
top -b -n1 -o %CPU | head -14 | tail -8
