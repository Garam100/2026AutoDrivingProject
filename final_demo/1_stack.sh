#!/bin/bash
# 이 스크립트는 이석규 담당
# [1/3] Simulator + RViz + localization (particle filter, EKF), LiDAR speed estimator, obstacle detector.
# Keep this terminal open. Ctrl+C ends everything started here.
source /home/misys/forza_ws/race_stack/final_demo/env.sh
bash "$FINAL_DEMO/stop.sh" quiet
LAUNCH_DIR=$(mktemp -d /tmp/berlin-sensor-speed.XXXXXXXX)
cd "$RACE_STACK" || exit 1
# launch copy of the stock base system whose EKF reads the LiDAR speed instead of the wheel odometry
python3 -m berlin_racing.launch_config "$LAUNCH_DIR" || { echo "[오류] 실행 설정을 만들지 못했습니다."; exit 1; }
trap 'bash "$FINAL_DEMO/stop.sh" quiet' EXIT

ros2 launch "$LAUNCH_DIR/sensor-speed.launch.xml" map_name:=berlin pose_source:=pf &
python3 sensor_speed_odom.py --laser-offset "$(cat "$LAUNCH_DIR/laser-offset.txt")" &
# stock detector; its map transform is remapped to the one our tracker publishes from the particle filter pose
ros2 run perception_cpp detect --ros-args --log-level info -r __node:=detect \
  --params-file "$RACE_STACK"/install/stack_master/share/stack_master/config/opponent_tracker_params_cpp.yaml \
  -r /tf:=/berlin/detector_tf -r /tf_static:=/berlin/detector_tf_static &

if [ "$1" != nopose ]; then
  python3 "$FINAL_DEMO/start_pose.py" || exit 1
fi
echo
echo "=================================================================="
echo " [1/3 준비 완료] 시뮬레이터와 위치 추정기가 켜졌습니다."
echo " 다음: 새 터미널에서  bash /home/misys/final_demo/2_race.sh 장애물수"
echo "=================================================================="
wait
