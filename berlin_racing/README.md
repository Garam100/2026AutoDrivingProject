# Berlin 주행 노드

| 수정할 기능 | 파일 | 주요 ROS2 토픽 |
|---|---|---|
| LiDAR 벽 정합, 장애물 범위와 추적 | `perception.py` | `/scan`, `/car_state/odom`, `/perception/detection/raw_obstacles` → `/perception/obstacles` |
| DP 회피 경로와 목표 속도 계산 | `planner.py` | 차량 상태와 장애물 → `/local_waypoints` |
| 상태 피드백 조향, 속도 보정, 안전 검사 | `controller.py` | `/local_waypoints`, 차량 상태와 LiDAR → `/drive` |
| 지도와 위치 예측 공통 코드 | `motion.py` | `/car_state/odom`, `/berlin/wall_fix` |

기본 실행은 세 노드를 한 프로세스에서 돌린다. 노드 사이의 데이터는 ROS2 토픽으로 전달된다. `/berlin/wall_fix`는 벽 정합 결과, `/berlin/obstacle_footprints`는 차체 여유 검사에 쓰는 장애물 중심과 표면이다.

## Berlin 시뮬레이션 실행

교수님 Docker 컨테이너에서 공개 Berlin 지도를 `stack_master/maps/berlin`에 둔다. 각 터미널에서 ROS2와 빌드된 스택을 불러온 뒤, 이 패키지와 `berlin_trajectory_driver.py`, `sensor_speed_odom.py`가 함께 있는 디렉터리로 이동한다.

```bash
source /opt/ros/humble/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
export BERLIN_MAP_DIR=/home/misys/forza_ws/race_stack/stack_master/maps/berlin
```

첫 번째 터미널에서 실행 설정을 만들고, 그 설정으로 시뮬레이터와 PF·EKF를 시작한다. 실행 설정은 임시 디렉터리에 생성된다. EKF의 속도 입력은 `/sensor_speed/odom`이고, 지도 위 위치는 PF 추정값을 사용한다.

```bash
export BERLIN_LAUNCH_DIR=$(mktemp -d /tmp/berlin-sensor-speed.XXXXXXXX)
python3 -m berlin_racing.launch_config "$BERLIN_LAUNCH_DIR"
printf '%s\n' "$BERLIN_LAUNCH_DIR"
ros2 launch "$BERLIN_LAUNCH_DIR/sensor-speed.launch.xml" map_name:=berlin pose_source:=pf
```

두 번째 터미널에서 LiDAR 속도 추정기를 실행한다. `BERLIN_LAUNCH_DIR`에는 첫 번째 터미널에 출력된 디렉터리를 넣는다.

```bash
python3 sensor_speed_odom.py --laser-offset "$(cat "$BERLIN_LAUNCH_DIR/laser-offset.txt")"
```

세 번째 터미널에서 교수님 검출기를 실행한다.

```bash
ros2 launch perception_cpp perception_launch.xml \
  param_file:="$(ros2 pkg prefix --share stack_master)/config/opponent_tracker_params_cpp.yaml"
```

교수님 절차대로 RViz에서 PF 초기 자세를 맞추고 Race Manager를 실행한다. 아래는 장애물 3개·자체 시드 2027 예시다.

```bash
ros2 launch race_manager race_manager_launch.xml \
  map_name:=berlin seed:=2027 num_obstacles:=3 plot:=true
```

채점기와 장애물 배치가 준비된 뒤 주행 노드를 실행한다.

```bash
python3 berlin_trajectory_driver.py "$BERLIN_MAP_DIR"
```

## 팀 코드 연결

팀 제어기를 사용할 때는 우리 추적기와 플래너만 실행한다.

```bash
python3 berlin_trajectory_driver.py "$BERLIN_MAP_DIR" --node tracker --node planner
```

팀 추적기를 사용할 때는 `/perception/obstacles`를 받아 플래너와 제어기를 실행한다.

```bash
python3 berlin_trajectory_driver.py "$BERLIN_MAP_DIR" --node planner --node controller --team-obstacles
```

`/local_waypoints`는 `f110_msgs/WpntArray`이고, 우리 제어기는 점마다 지도 좌표·진행 방향·곡률·목표 속도를 읽는다. 팀 추적기는 장애물이 없을 때도 빈 `ObstacleArray`를 발행해야 한다. 우리 제어기와 팀 제어기 중 하나만 `/drive`를 발행하도록 실행한다.
