# Berlin 주행 노드

| 수정할 기능 | 파일 | 주요 ROS2 토픽 |
|---|---|---|
| LiDAR 벽 정합, 장애물 범위와 추적 | `perception.py` | `/scan`, `/car_state/odom`, `/perception/detection/raw_obstacles` → `/perception/obstacles` |
| DP 회피 경로와 목표 속도 계산 | `planner.py` | 차량 상태와 장애물 → `/local_waypoints` |
| PP 조향, 속도 보정, 안전 검사 | `controller.py` | `/local_waypoints`, 차량 상태와 LiDAR → `/drive` |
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

## 속도 제한과 정지 탈출 (이석규)

`controller.py`의 마지막 단계에서 속도 명령을 아래 제한 중 가장 낮은 값으로 자른다.

- `grip_speed_limit`: 타이어 마찰, 앞 경로 곡률, 현재 조향각, 가속 경사로 정한 제한
- `sight_speed_limit`: LiDAR로 보이는 경로 안에서 멈출 수 있는 속도로 정한 제한
- `wall_pass_limit`: 앞 6 m 경로가 벽에서 0.40 m 안쪽으로 지나면 그 지점에서 2.6 m/s가 되도록 미리 감속(레이싱라인은 벽에서 0.44 m 이상이라 장애물 회피 경로에만 걸린다)

앞으로 갈 수 없는 정지 상태에서는 다음 순서로 빠져나온다.

1. `tick` 저속 분기가 근거리 스캔으로 다섯 방향을 검사한다.
2. 출발할 수 있는 방향이 없으면 여유가 가장 큰 쪽으로 바퀴를 돌린다.
3. 후진은 하지 않는다(평가 기준상 후진 불가). 정지 상태 출발은 차체 여유를 최대 1.5 cm까지 써서 앞으로만 나가며, 0.030 m 하한 아래로는 내려가지 않는다.

플래너 `box_clear`는 차체 앞 0.32 m 원을 더해 시뮬레이터 충돌 박스 앞끝(0.435 m)까지 덮고, `forward_recovery`도 같은 앞끝으로 검사한다.

차체 앞끝은 시뮬레이터 충돌 박스와 같은 0.435 m(레이저 0.27 m + (lf+lr)/2)로 검사한다. 앞 8 m에 장애물이 없으면 `sight_speed_limit`의 검사 범위를 8 m로 고정해 직선에서 가속을 늦추지 않는다.

현재 브랜치 코드(후진 제거 + 벽 근접 감속): 20조건(기존 10 + 새 seed 10) × 10랩에서 충돌 0, 18/20 완주(시뮬레이션, 각 조건 한 회). 자세한 내용은 아래 문서 2.3절.

시험 결과와 비교는 [`docs/lsk_berlin_speed_results.md`](../docs/lsk_berlin_speed_results.md)에 있다.

`/local_waypoints`는 `f110_msgs/WpntArray`이고, 우리 제어기는 점마다 지도 좌표·진행 방향·곡률·목표 속도를 읽는다. 팀 추적기는 장애물이 없을 때도 빈 `ObstacleArray`를 발행해야 한다. 우리 제어기와 팀 제어기 중 하나만 `/drive`를 발행하도록 실행한다.
