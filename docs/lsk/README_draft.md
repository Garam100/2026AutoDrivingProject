# misys final demo — berlin (시뮬레이션)

> 초안 (2026-11-26). `UNVERIFIED`는 아직 확인하지 않은 내용이다. 팀 확인 후 지운다.

## [레이스 스택 사용법]

모든 명령은 컨테이너 안 `race_stack`에서 실행한다.

```bash
cd /home/misys/forza_ws/race_stack
source /opt/ros/humble/setup.bash && source .activate_forza.sh && source install/setup.bash
```

1. 레이스 스택을 실행한다. 시뮬레이터, EKF, 파티클 필터, lattice planner가 함께 뜬다.

   ```bash
   ros2 launch lattice_planner final_demo_launch.xml map_name:=berlin
   ```

2. 차를 출발점에 놓는다. 운영자가 할 일이다. RViz의 `2D Pose Estimate`를 쓰거나, 레이싱라인 첫 점에 놓는 아래 보조 명령을 쓴다. 파티클 필터도 같은 `/initialpose`로 초기화된다.

   ```bash
   ros2 run lattice_planner start_pose stack_master/maps/berlin/global_waypoints.json
   ```

3. 레이스 매니저를 실행한다.

   ```bash
   ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=<SEED> num_obstacles:=<1|3|5>
   ```

   - **출발 조건**: 플래너는 레이스 매니저가 켜진 것을 확인하고(`/sim/lap_count` 발행자 생김) 10초 뒤에 출발한다. 첫 장애물 배치에 약 8초가 걸리기 때문이다.
   - **즉시 출발**: 기다리지 않으려면 1단계 명령에 `start_delay:=-1`을 붙인다. 레이스 매니저 없이 달릴 때도 이 옵션이 필요하다.

4. 끝낼 때는 레이스 매니저 터미널에서 Ctrl-C를 누른다. 결과 JSON은 `race_result/`에 남는다.

**권장 실행 조건**: rviz와 다른 프로그램을 끄고 실행한다. rviz는 시뮬레이터 launch(`f1tenth_gym_ros/gym_bridge_launch.py`)가 띄운다. gym 쪽은 수정하지 않았으므로, 출발 전에 rviz 창을 직접 닫는다. 같은 코드도 PC가 바쁘면 플래너 주기가 29 ms에서 최대 170 ms까지 늘어나고, 랩 중앙값이 약 14 s에서 20 s 이상으로 나빠진다. 아래 자체 평가 결과 참고.

**선택 옵션**: 주기별 기록 CSV를 남기려면 `trace_file:=/tmp/trace.csv`를 준다. 기본은 끔이며, 기록에는 추정 위치와 명령만 담긴다.

## [변경 사항들]

### 1. 새 패키지 `planner/local_planners/lattice_planner`

최종 데모의 주행 노드 하나다. 플래너 하나와 제어기 하나로 구성된다.

- **인지**:
  - 라이다 점을 PF 위치로 지도 좌표에 투영한다.
  - 지도 벽(distance transform)에서 떨어진 점만 장애물 후보로 남긴다.
  - 후보 점을 3초 동안 기억한다.
  - 기억한 점을 군집으로 묶고, 각 군집에 한 변 0.3 m 정사각형을 맞춘다. L자 맞춤은 팀 라이브러리 `frenet_conversion.square_fit`을 쓴다(Zhang et al., IV 2017).
- **플래너: Frenet lattice** (Werling et al. 2010; PythonRobotics FrenetOptimalTrajectory 아이디어):
  - 경로 후보: 레이싱라인 기준 Frenet 좌표에서 quintic 횡이동 후보 수백 개를 만든다.
  - 충돌 검사: 차체를 원 4개로 근사하고, 벽과 장애물에 대한 여유를 검사한다. 여유는 속도에 비례해 커진다.
  - 경로 선택: 비용(레이싱라인 이탈, 직전 목표와의 일관성, 여유, 곡률)이 가장 낮은 경로를 고른다.
  - 감속 후 재검사: 안전한 경로가 없으면 낮춘 속도(0.7v, 0.5v, 0.3v)로 다시 검사한다.
- **속도**:
  - 레이싱라인 속도 × 0.95를 기본으로 한다(`speed_scale`).
  - 경로 곡률(횡가속 9 m/s²), 제동 거리, 라이다로 보이는 거리, 좁은 틈 여유로 제한한다.
- **제어기**:
  - Pure pursuit를 쓴다.
  - Lookahead는 0.5 m + 0.18·v다.
  - 급커브에서는 Regulated Pure Pursuit 아이디어로 lookahead를 줄인다(Macenski et al.).
- **복구: 전진 전용 Hybrid A\*** (PythonRobotics HybridAStar 아이디어):
  - **쓰는 때**: lattice가 경로를 못 찾고 차가 멈춘 경우에만 쓴다. 별도 플래너를 전환(MUX)하는 구조가 아니라, 같은 플래너가 막혔을 때 쓰는 탈출 단계다. 후진은 하지 않는다.
  - **추종 중 장애물이 드러날 때**: 모서리에 가려졌던 장애물이 드러나 차체 여유가 한 주기에 0.05 m 이상 줄고 0.02 m 아래가 되면, 정지하고 경로를 다시 찾는다.
- **GT**:
  - 주행에 쓰지 않는다. 위치는 `/pf/viz/inferred_pose`, 속도는 `/early_fusion/odom`에서 받는다.
  - 개발 중에 쓰던 GT 분기와 디버그 기록 코드는 제출본에서 지웠다.
- **하드코딩**: 구간별 파라미터나 좌표를 하드코딩하지 않는다. 모든 규칙은 트랙 어디서나 똑같이 적용된다.
- **launch**: `final_demo_launch.xml`(base_system + 플래너), `lattice_planner_launch.xml`(플래너만).

### 2. 파티클 필터 (`particle_filter/particle_filter/particle_filter.py`, `config/localize.yaml`)

- **센서 모델 표**: 대각선 값의 중앙값으로 나눠 정규화했다.
- **오도메트리 변위**: 라이다 프레임 기준으로 바꿨다(LASER_OFFSET 0.27 m).
- **시각**: 추정 위치에 그 위치를 맞춘 스캔의 시각을 붙인다.
- **설정**: 입자 3000 → 600, angle_step 9 → 18(빔 60개), motion dispersion x/y/θ 0.02/0.01/0.10 → 0.12/0.08/0.05.
- **효과**: 업데이트가 63 ms에서 5.8 ms로 빨라졌다. 정확도는 같았고, 고속에서 위치 지연이 줄었다.

### 3. 기타 (base_system이 띄우는 노드)

- `frenet_odom_republisher`: GT 토픽을 쓸 때만 큐 깊이를 1로 줄였다. PF 경로는 원본과 같다.
- `speed_scaler`: 웨이포인트 메시지를 깊은 복사(deepcopy)해서, 타이머가 돌 때마다 속도 배율이 누적되던 버그를 고쳤다.

### 4. 이전 작업(hyhall12 PP 스택)의 수정

- **대상**: `controller_cpp`, `spline_planner`, `state_machine`, `perception`, `frenet_conversion`.
- **최종 데모와의 관계**: 최종 데모에서는 실행되지 않는다. `final_demo_launch.xml`은 이 노드들을 띄우지 않는다.
- **patch10 되돌림 (2026-11-26)**: 실험용으로 충돌 여유를 줄였던 patch10은 원래 값으로 되돌렸다.
  - `spline_planner.py`: OBS_MARGIN 0.07 → 0.10, spline_bound_mindist 0.19 → 0.25
  - `vehicle_footprint.py`: 불확실성과 기본 여유를 원래 값으로
  - `state_machine_params.yaml`: lateral_width_ot_m 0.07 → 0.1

## [내부 조사가 요구되는 파일들]

| 파일 | 이유 |
|---|---|
| `planner/local_planners/lattice_planner/lattice_planner/lattice_planner_node.py` | 주행 노드 전체: 인지, 플래너, 속도, 제어, 복구 |
| `planner/local_planners/lattice_planner/lattice_planner/hafast.py` | 복구용 Hybrid A* |
| `particle_filter/particle_filter/particle_filter.py`, `particle_filter/config/localize.yaml` | 위치 추정 수정 |
| `utilities/libraries/frenet_conversion/frenet_conversion/square_fit.py` | 장애물 정사각형 맞춤(팀 라이브러리) |

**참고**: 플래너는 `/sim/lap_count`를 구독한다. 위치 정보가 아니라 레이스 매니저의 랩 경계 신호이고, 두 군데에만 쓴다.
- 장애물이 다시 배치될 때 기억한 장애물 점을 비운다.
- 위 '출발 조건'에서 레이스 매니저가 켜졌는지 확인한다.

이 토픽이 없으면 기억은 3초 뒤 자동으로 지워진다. 다만 출발 조건이 영원히 충족되지 않으므로, 그때는 `start_delay:=-1`로 실행해야 한다.

## [자체 평가 결과]

- **조건**:
  - berlin, PF 위치(GT 미사용), 레이스 매니저 기본 설정
  - seed 8개 × 장애물 수 {1, 3, 4, 5}
  - 런마다 3분 또는 10랩
  - rviz 끔
- **측정 기간**: 2026-11-24 ~ 11-26
- **seed와 장애물 수**: 2/3, 12/3, 1/4, 13/5, 208357/5, 14/1, 15/5, 11/1

| 측정 | 런 수 | 충돌로 끝난 런 | 무충돌 랩 | 랩 중앙값 | 최고 랩 | 13초 이하 랩 |
|---|---|---|---|---|---|---|
| **제출 패키지 `lattice_planner`, 2026-11-26** | 16 | 4 | 135 | 13.2–14.0 s | 10.56 s | 57 |
| 최종본(v89, 패키지 전), PC 한가할 때 | 16 | 4 | 130 | 13.9–14.3 s | 11.05 s | 48 |
| 최종본(v89), PC 바쁠 때 | 16 | 9 | 49 | 19.3–21.0 s | 12.46 s | 3 |
| 이전 채택본(v74), 같은 조건 | 14 | 7 | 98 | 14.6–17.6 s | 11.15 s | 23 |

- **충돌 위치**: 남은 충돌은 두 곳에 몰려 있다.
  - **급커브 꼭짓점**: 좁은 틈에서 벽이나 장애물에 닿는다.
  - **출발선 직후 직선**: 랩 경계에서 장애물이 다시 배치되면서 시뮬레이터가 약 1초 멈춘다. 직후 PF 위치가 튀고, 바로 앞(5 m 이상)에 새 장애물이 생긴다.
- **최고 랩**: 10.7–11.2 s가 여러 seed에서 나왔다.
- **PC 부하**: 결과가 PC 부하에 크게 좌우된다. 위 두 v89 행은 같은 코드다.
