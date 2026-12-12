#!/bin/bash
# 이 스크립트는 이석규 담당
# Ends every process of a previous run (simulator, RViz, localization, detector, race manager, driving nodes).
pkill -INT -f 'berlin_trajectory_driver' 2>/dev/null
pkill -INT -f 'ros2 launch' 2>/dev/null
sleep 3
pkill -9 -f 'ros2 launch|gym_bridge|particle_filter|ekf_node|frenet_odom|global_traj|speed_scaler|obstacle_spawner|scorer|map_server|global_parameter|lifecycle_manager|robot_state_publisher|berlin_trajectory_driver|sensor_speed_odom|perception_cpp|race_manager|rviz2|start_pose.py|wait_sim.py' 2>/dev/null
sleep 1
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
[ "$1" = quiet ] || echo "[정리 완료] 이전 실행의 프로세스를 모두 끝냈습니다."
