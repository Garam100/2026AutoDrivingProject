# 14조 Berlin 레이스 스택

팀원: 김태우(20233083, Kimwoo666) · 백가람(20241927, Garam100) · 안소연(20252742, thduus) · 이석규(20231779, leeseokku)


## [레이스 스택 사용법]

평가 PC에는 `misys:final_demo` 이미지로 만든 컨테이너 `team14_demo`가 있습니다. 아래 명령은 모두 PC 터미널(컨테이너 밖)에서 그대로 복사해 붙여 넣으면 됩니다. 

> 컨테이너를 다른 이름으로 새로 만들었다면, 아래 명령의 `team14_demo`를 그 이름으로 바꿔 주세요. (이름은 `docker ps -a`의 NAMES 칸에서 확인)

### 0. (forza_full 컨테이너에서만) 설치

`misys:final_demo` 컨테이너에서는 이미 설치되어 있으므로 이 단계를 건너뜁니다. `misys:forza_full` 컨테이너 안에서 실행합니다.

```bash
cd /home/misys
sudo bash install_final_demo.sh
```

- 2~5분 걸리며, 마지막에 `INSTALL_OK`가 나오면 성공입니다.

### 1. 컨테이너 켜기

```bash
docker start team14_demo
```

`team14_demo` 한 줄이 나오면 됩니다. 이미 켜져 있어도 괜찮습니다.

### 2. 터미널 1: 시뮬레이터 · RViz · 위치 추정

```bash
docker exec -it team14_demo bash /home/misys/final_demo/1_stack.sh
```

- 시뮬레이터, RViz, 파티클 필터, EKF, LiDAR 속도 추정기, 장애물 검출기가 켜집니다.
- 차의 시작 위치는 스크립트가 자동으로 지정합니다.
- `[1/3 준비 완료] 시뮬레이터와 위치 추정기가 켜졌습니다.`가 나오면 다음 단계로 갑니다(약 40초). 이 터미널은 그대로 둡니다.

### 3. 터미널 2: Race Manager (장애물 · 채점기)

새 터미널을 열고 장애물 수와 seed를 넣어 실행합니다.

```bash
docker exec -it team14_demo bash /home/misys/final_demo/2_race.sh 3 2027     # 장애물 3개, seed 2027
```

결과 창이 뜨고 RViz에 장애물이 나타나면 다음 단계로 갑니다. 이 터미널도 그대로 둡니다.

### 4. 터미널 3: 주행

새 터미널을 열고 실행합니다.

```bash
docker exec -it team14_demo bash /home/misys/final_demo/3_drive.sh
```

- 장애물 추적기, 플래너, 컨트롤러가 각각 별도 프로세스로 켜집니다.
- `predictor_ready`가 세 번 출력되면 차가 스스로 출발합니다.
- 10랩을 돌거나 3분이 지나면 결과 창의 기록이 멈춥니다.

### 5. 종료 · 다시 실행

터미널 3 → 터미널 2 → 터미널 1 순서로 각각 `Ctrl+C`를 누릅니다. (안 꺼지면 그 터미널을 한 번 클릭하고 다시 `Ctrl+C`)

그래도 창이나 프로세스가 남아 있으면 아래 명령을 실행합니다.

```bash
docker exec team14_demo bash /home/misys/final_demo/stop.sh
```

다른 조건으로 다시 돌릴 때는 2번부터 다시 시작합니다.


---

## [변경 사항들]

### 추가한 파일

| 경로 | 내용 |
|---|---|
| `berlin_racing/__init__.py` | 주행 패키지 |
| `berlin_racing/entry.py` | 추적기 · 플래너 · 컨트롤러 노드 실행 (노드별 프로세스) |
| `berlin_racing/perception.py` | 벽 정합, LiDAR 장애물 인식 · 추적, 검출기에 PF 자세 전달 (`berlin_obstacle_tracker`) |
| `berlin_racing/planner.py` | DP 회피 경로, 곡률 최소화, 목표 속도 (`berlin_local_planner`) |
| `berlin_racing/controller.py` | 예측 Pure Pursuit, 차체 여유 검사, 속도 제한 (`berlin_controller`) |
| `berlin_racing/motion.py` | 지도 · 거리장 · 레이스라인, 명령 시점 자세 예측 공통 코드 |
| `berlin_racing/obstacles.py` | 장애물 입력 선택 |
| `berlin_racing/topics.py` | 토픽 이름 상수 |
| `berlin_racing/launch_config.py` | 실행 설정 생성 (EKF 속도 입력을 `/sensor_speed/odom`으로 교체) |
| `berlin_trajectory_driver.py` | 주행 노드 실행 진입점 |
| `sensor_speed_odom.py` | LiDAR ICP 속도 추정기 (`lidar_speed_estimator`) |
| `final_demo/1_stack.sh`, `2_race.sh`, `3_drive.sh` | 터미널 3개 실행 스크립트 |
| `final_demo/env.sh`, `stop.sh` | 공통 환경 설정, 전체 종료 |
| `final_demo/start_pose.py` | 시작 위치를 파티클 필터에 자동 전달 (RViz 2D Pose Estimate와 같은 메시지) |
| `final_demo/wait_sim.py` | 시뮬레이터가 안정될 때까지 주행 시작 대기 |
| `final_demo/tools/install_head.sh`, `make_install.sh` | `install_final_demo.sh` 생성기 |
| `docs/berlin_racing_results.md` | 김태우 시험 기록 |
| `docs/lsk_berlin_speed_results.md` | 이석규 시험 기록 |

### 수정한 파일

| 경로 | 내용 |
|---|---|
| `particle_filter/particle_filter/particle_filter.py` | 2D Pose Estimate로 차를 옮긴 뒤 위치를 잃지 않게 함, 지도 서버가 늦게 켜지면 지도를 다시 요청 |
| `particle_filter/config/localize.yaml` | 파티클 필터 설정 |


### 원본 노드의 실행 방식 변경 (원본 파일은 수정하지 않음)

| 원본 노드 | 바꾼 점 | 위치 |
|---|---|---|
| `ekf_filter_node` | 속도 입력 `odom0`을 `/car_state/odom_GT` → `/sensor_speed/odom`으로 교체 (IMU 입력은 그대로) | `launch_config.py`가 만든 실행 설정 |
| `detect` (perception_cpp) | `/tf`를 `/berlin/detector_tf`로 리맵해, 시뮬레이터 정답 TF 대신 추적기가 PF 자세로 만든 변환을 씀 | `final_demo/1_stack.sh` |


---

## [내부 조사가 요구되는 파일들]

> 커밋 기록 `/home/misys/git_commit_history.txt`는 최종 코드에 포함되지 않은 브랜치까지 팀 저장소의 모든 브랜치를 담도록 `git log --stat --remotes=origin`으로 추출했습니다.

### 김태우 (20233083, Kimwoo666)

| 파일 | 담당 |
|---|---|
| `sensor_speed_odom.py` | 전체 (LiDAR ICP 속도 추정) |
| `berlin_racing/perception.py` | 벽 정합, 장애물 인식 · 추적 (`match_walls`, `obstacle_surfaces`, `update_tracks` 등) |
| `berlin_racing/planner.py` | DP 플래너 (`corridor`, `box_clear`, `passband`, `refine_offsets`, `profile` 등) |
| `berlin_racing/controller.py` | 예측 Pure Pursuit, 차체 검사 (`tracking_steer`, `body_forecast`, `footprint_margin` 등) |
| `berlin_racing/motion.py`, `obstacles.py`, `topics.py`, `launch_config.py`, `entry.py` | 공통 코드 |
| `berlin_trajectory_driver.py` | 실행 진입점 |

### 이석규 (20231779, leeseokku)

| 파일 | 담당 |
|---|---|
| `berlin_racing/controller.py` | 속도 제한 (`grip_speed_limit`, `sight_speed_limit`, `wall_pass_limit`, `stable_braking`), 속도 관측기 (`observed_speed`, `fused_speed`), `rolled_state`, 김태우 함수 6개 수정 |
| `berlin_racing/planner.py` | `kinematic_route`, `route_aligned`, `entry_guides`, `path_wall_gap`, `wall_pulled`, 김태우 함수 5개 수정 |
| `berlin_racing/perception.py` | `relay_detector_tf`(GT 없는 검출), `detector_holds`, 김태우 함수 5개 수정 |
| `berlin_racing/entry.py` | 노드별 프로세스 실행 |
| `particle_filter/particle_filter/particle_filter.py`, `particle_filter/config/localize.yaml` | 원본 수정 (`(수정: 이석규)` 표시) |
| `final_demo/` 전체 | 실행 · 설치 스크립트, 커밋 기록 |


### 백가람 (20241927, Garam100)

| 파일 | 담당 |
|---|---|
| `README.md` | 최종 README |
| team14_final_presentation| 최종 발표 자료 |
| `final_demo.mp4` | 최종 데모 영상 |

### 안소연 (20252742, thduus)

| 파일 | 담당 |
|---|---|
| team14_final_presentation| 최종 발표 자료 |

### 최종 코드에 포함되지 않은 시도 (팀원 동의 후 기재)

아래 브랜치는 시험했지만 최종 코드에 **포함되지 않았습니다.** 다른 접근법을 시도한 기록으로 남깁니다.

| 브랜치 | 담당 | 내용 |
|---|---|---|
| `exp/kw-berlin-pf-detector` | 김태우 | PF 자세로 장애물 검출 (GT TF 제거) |
| `exp/kw-berlin-state-feedback` | 김태우 | 상태 피드백 조향 실험 |
| `exp/lsk-lattice-planner` | 이석규 | 격자 플래너 실험 |
| `feat/bgr-speed-profile` | 백가람 | 회피 경로 forward-backward 속도 프로파일 |
| `exp/garam/mpc` | 백가람 | MPC 플래너 실험 |


---

## [자체 평가 결과]

| 항목 | 값 |
|---|---|
| obs1_best_lap_time | 8.85 s |
| obs1_highest_lap_count | 10 |
| obs3_best_lap_time | 9.22 s |
| obs3_highest_lap_count | 10 |
| obs5_best_lap_time | 9.78 s |
| obs5_highest_lap_count | 10 |
