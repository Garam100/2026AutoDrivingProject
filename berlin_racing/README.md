# Berlin 주행 노드

| 수정할 기능 | 파일 | 주요 ROS2 토픽 |
|---|---|---|
| LiDAR 벽 정합, 장애물 범위와 추적 | `perception.py` | `/scan`, `/car_state/odom`, `/perception/detection/raw_obstacles` → `/perception/obstacles` |
| DP 회피 경로와 목표 속도 계산 | `planner.py` | 차량 상태와 장애물 → `/local_waypoints` |
| PP 조향, 속도 보정, 안전 검사 | `controller.py` | `/local_waypoints`, 차량 상태와 LiDAR → `/drive` |
| 지도와 위치 예측 공통 코드 | `motion.py` | `/car_state/odom`, `/berlin/wall_fix` |

기본 실행은 세 노드를 한 프로세스에서 돌린다. 노드 사이의 데이터는 ROS2 토픽으로 전달된다. `/berlin/wall_fix`는 벽 정합 결과, `/berlin/obstacle_footprints`는 차체 여유 검사에 쓰는 장애물 중심과 표면이다.

## Berlin 시뮬레이션 실행

최종 데모에서는 아래 과정을 스크립트 세 개로 묶었다(이석규). 터미널마다 한 줄씩 실행한다. 자세한 내용은 맨 아래 "GT 없는 검출·좁은 틈 통과·재배치" 절.

```bash
bash /home/misys/forza_ws/race_stack/final_demo/1_stack.sh        # 시뮬레이터, RViz, PF·EKF, LiDAR 속도, 검출기, 시작 자세
bash /home/misys/forza_ws/race_stack/final_demo/2_race.sh 3       # race manager, 끝의 숫자가 장애물 수
bash /home/misys/forza_ws/race_stack/final_demo/3_drive.sh        # 추적기·플래너·제어기
```

아래는 같은 일을 손으로 하는 절차다.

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

세 번째 터미널에서 교수님 검출기를 실행한다. `/tf`를 우리 추적기가 PF 자세로 만든 `/berlin/detector_tf`로 remap해서 띄운다. `perception_launch.xml`로 그냥 띄우면 검출기가 `/tf`에 있는 시뮬레이터의 실제 자세(GT)로 장애물을 지도에 올리므로 쓰지 않는다(이석규).

```bash
ros2 run perception_cpp detect --ros-args -r __node:=detect \
  --params-file "$(ros2 pkg prefix --share stack_master)/config/opponent_tracker_params_cpp.yaml" \
  -r /tf:=/berlin/detector_tf -r /tf_static:=/berlin/detector_tf_static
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

`--node` 없이 실행하면 추적기·플래너·제어기를 각각 별도 프로세스로 띄운다(제어 주기 20 ms를 지키기 위함, 이석규). Ctrl+C 한 번으로 셋 다 끝난다. `--node`를 지정하면 지정한 노드만 한 프로세스에서 돈다.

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
- `stable_braking`: 여유 제동(차체 예측·비상 탐색)이 아닌 감속은 속도별 요 안정 한계 + 1.5 m/s²까지만 쓴다(5 m/s 넘는 속도에서 조향 중 최대 제동으로 스핀하던 문제)

제어기가 쓰는 현재 속도는 `observed_speed`(속도 관측기)가 만든다. 보낸 속도 명령으로 시뮬레이터 속도 루프를 적분하고(`fused_speed`) `/car_state/odom` 속도로 천천히 보정한다. 입력은 `/car_state/odom`과 자기 명령뿐이고 GT는 쓰지 않는다.

플래너 `wall_pulled`는 장애물이 없는 구간에서 벽 0.40 m 안으로 들어가는 경로를 레이싱라인 쪽으로 당긴다.

앞으로 갈 수 없는 정지 상태에서는 다음 순서로 빠져나온다.

1. `tick` 저속 분기가 근거리 스캔으로 다섯 방향을 검사한다.
2. 출발할 수 있는 방향이 없으면 여유가 가장 큰 쪽으로 바퀴를 돌린다.
3. 후진은 하지 않는다(평가 기준상 후진 불가). 정지 상태 출발은 차체 여유를 최대 1.5 cm까지 써서 앞으로만 나가며, 0.030 m 하한 아래로는 내려가지 않는다.

플래너 `box_clear`는 차체 앞 0.32 m 원을 더해 시뮬레이터 충돌 박스 앞끝(0.435 m)까지 덮고, `forward_recovery`도 같은 앞끝으로 검사한다.

차체 앞끝은 시뮬레이터 충돌 박스와 같은 0.435 m(레이저 0.27 m + (lf+lr)/2)로 검사한다. 앞 8 m에 장애물이 없으면 `sight_speed_limit`의 검사 범위를 8 m로 고정해 직선에서 가속을 늦추지 않는다.

제어기 `rolled_state`는 50~90 ms 지난 odometry를 그 뒤에 보낸 조향·속도 명령으로 차량 모델에 굴려 명령 시점의 상태를 만들고, 조향 예측을 거기서 시작한다(긴 굽이에서 조향이 후보 사이를 오가던 문제). 입력은 `/car_state/odom`과 자기 명령뿐이다.

현재 코드(2026-12-09): seed 2051~2070 20조건 × 10랩에서 충돌 0, 19/20 완주, 완주 19조건 평균 10.39초, 최고 랩 8.94초(시뮬레이션, 각 조건 한 회). 헤어핀 출구 시케인 배치(seed 2055/3, 2072/3, 2080/5, 2083/5)에서는 실행에 따라 충돌 없이 멈춘다. 자세한 내용은 아래 문서 2.4~2.5절.

시험 결과와 비교는 [`docs/lsk_berlin_speed_results.md`](../docs/lsk_berlin_speed_results.md)에 있다.

## GT 없는 검출·좁은 틈 통과·재배치 (이석규, 2026-12-10~12)

- `perception.py` `relay_detector_tf`: 기본 검출 노드는 TF `map → 스캔 frame`으로 장애물을 지도에 올리는데 `/tf`의 그 변환은 시뮬레이터의 실제 자세다. PF의 `map → laser` 변환을 스캔 frame 이름으로 `/berlin/detector_tf`에 다시 내고, 검출기는 `/tf`를 이 토픽으로 remap해서 띄운다. 검출기가 볼 수 있는 자세는 PF 추정값뿐이다. 검출기 소스는 건드리지 않았다.
- `perception.py` `detector_holds`: 차가 장애물 옆에 오면 스캔 추적이 끊기고 검출기 추적값(차 쪽으로 5~14 cm 치우침)으로 바뀌던 것을, 확정된 스캔 추적은 자기 중심값을 유지하게 했다.
- `planner.py` `entry_guides`, `route_aligned`, `kinematic_route`: 굽은 구간에 장애물이 겹친 배치에서 넓고 이른 진입을 먼저 시도하고, 격자 경로가 차 방향과 어긋나면 조향 한계 안에서 칸마다 최선 상태 하나를 남기는 탐색으로 경로를 찾는다. 좌표나 구간 번호는 쓰지 않는다.
- `particle_filter.py`: 2D Pose Estimate로 차를 옮기면 0.3초 동안 오도메트리 변화를 버리고 같은 자세로 입자를 다시 뿌린다(옮긴 뒤 위치를 잃던 문제). map_server가 아직 활성화 전이면 지도를 다시 요청한다(시작 때 노드가 죽던 문제).
- `final_demo/`: 실행 스크립트 `1_stack.sh`, `2_race.sh`, `3_drive.sh`, `stop.sh`와 설치 스크립트 생성기 `tools/make_install.sh`.

현재 코드(2026-12-12, 12-11 공지의 채점기·시작 자세, 센서 노이즈를 직접 넣은 시험, seed 2071~2090 20조건, 각 조건 한 회):

| 환경 | 장애물 1개 | 3개 | 5개 | 충돌 |
|---|---|---|---|---|
| 실습실 PC: 첫 세션 10랩 / 묶음 최고 랩 | 6/6 / 8.82초 | 5/6 / 9.10초 | 7/8 / 9.58초 | 0 |
| 노트북: 첫 세션 10랩 / 묶음 최고 랩 | 6/6 / 9.06초 | 5/6 / 9.39초 | 7/8 / 9.89초 | 0 |

10랩을 못 채운 두 조건(2072/3, 2080/5)은 6랩 뒤 헤어핀 출구에서 충돌 없이 멈춘다. 일부러 고른 정지 seed 12조건에서는 10랩 세션 9/12이고, 975/3에서 출발 직후 벽에 1회 닿았다(같은 조건 7회 중 1회). 자세한 내용은 아래 문서 2.6절.

`/local_waypoints`는 `f110_msgs/WpntArray`이고, 우리 제어기는 점마다 지도 좌표·진행 방향·곡률·목표 속도를 읽는다. 팀 추적기는 장애물이 없을 때도 빈 `ObstacleArray`를 발행해야 한다. 우리 제어기와 팀 제어기 중 하나만 `/drive`를 발행하도록 실행한다.
