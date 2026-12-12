# 이 스크립트는 이석규 담당
# Sourced by the scripts in this folder: ROS 2 and the built race stack.
source /opt/ros/humble/setup.bash
cd /home/misys/forza_ws/race_stack || { echo "[오류] /home/misys/forza_ws/race_stack 이 없습니다."; exit 1; }
source .activate_forza.sh > /dev/null
source install/setup.bash
export RACE_STACK=/home/misys/forza_ws/race_stack
export FINAL_DEMO=$RACE_STACK/final_demo
export BERLIN_MAP_DIR=$RACE_STACK/stack_master/maps/berlin
