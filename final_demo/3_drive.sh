#!/bin/bash
# 이 스크립트는 이석규 담당
# [3/3] Driving nodes: obstacle tracker, planner, controller (one process each). The car starts by itself
# once "predictor_ready" has been printed three times. Ctrl+C stops the car.
source /home/misys/forza_ws/race_stack/final_demo/env.sh
cd "$RACE_STACK" || exit 1
python3 "$FINAL_DEMO/wait_sim.py" || exit 1  # a simulator that is still compiling would break the localization
python3 berlin_trajectory_driver.py "$BERLIN_MAP_DIR"
