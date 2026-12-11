#!/bin/bash
# 이 스크립트는 이석규 담당
# [2/3] Race manager (obstacles, scorer, live report). usage: bash 2_race.sh NUM_OBSTACLES [SEED]
source /home/misys/forza_ws/race_stack/final_demo/env.sh
NUM=${1:?사용법: bash /home/misys/final_demo/2_race.sh 장애물수 [seed]   예: bash /home/misys/final_demo/2_race.sh 3 2027}
SEED=${2:--1}
echo " 장애물이 나타나면 새 터미널에서  bash /home/misys/final_demo/3_drive.sh"
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:="$SEED" num_obstacles:="$NUM" plot:="${PLOT:-true}" log_dir:="${RACE_LOG_DIR:-race_result}"
