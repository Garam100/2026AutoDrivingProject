#!/bin/bash
# where is the particle filter launched in sim, and with which config
source /opt/ros/humble/setup.bash
cd /home/misys/forza_ws/race_stack
source install/setup.bash
p=$(ros2 pkg prefix frenet_odom_republisher)
echo "prefix $p"
ls $p/share/frenet_odom_republisher/launch
grep -n -i 'include\|particle\|localize\|yaml' $p/share/frenet_odom_republisher/launch/*.xml
grep -rn -i 'particle_filter' --include=*.py --include=*.xml $(ros2 pkg prefix particle_filter)/share/particle_filter/launch | head
ps -eo pid,args | grep -i particle | grep -v grep | cut -c1-400
