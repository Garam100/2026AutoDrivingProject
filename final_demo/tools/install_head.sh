#!/bin/bash
# install_final_demo.sh
# misys:forza_full 컨테이너 안에서 실행한다:   bash install_final_demo.sh
# 이 파일 하나에 우리 팀이 고치거나 추가한 파일이 모두 들어 있다(아래 __PAYLOAD__ 뒤, tar.gz를 base64로 적은 것).
# 파일은 팀 저장소와 같은 위치, 즉 /home/misys/forza_ws/race_stack 아래에 놓인다.
#   1) 주행 코드(berlin_racing/, berlin_trajectory_driver.py, sensor_speed_odom.py)와 실행 스크립트(final_demo/)를 푼다
#   2) particle_filter 의 두 파일을 수정본으로 바꾼다(원본은 final_demo/backup_forza_full 에 보관). berlin 지도가 없으면 넣는다
#   3) particle_filter 를 빌드한다
#   4) 주행 코드를 한 번 실행해 numba 컴파일을 끝내 둔다
# F1Tenth gym 은 건드리지 않는다. race manager 와 sim.yaml 은 12-11 배포본(final_setting)이 아닐 때만 교수님 배포 파일
# 5개를 수정 없이 넣고 다시 빌드한다. 여러 번 실행해도 결과는 같다.
# 이 스크립트는 이석규 담당
[ -n "$BASH_VERSION" ] || exec bash "$0" "$@"

WS=/home/misys/forza_ws/race_stack
fail() { echo; echo "[설치 실패] $*"; exit 1; }

[ -d "$WS/install" ] || fail "$WS/install 이 없습니다. misys:forza_full 컨테이너 안에서 실행하세요."
[ -w "$WS" ] || fail "$WS 에 쓸 수 없습니다. 컨테이너의 기본 사용자(misys) 또는 root 로 실행하세요."

echo "[1/4] 파일 풀기 -> $WS"
STAGE=$(mktemp -d) || fail "임시 폴더를 만들 수 없습니다."
sed '1,/^__PAYLOAD__$/d' "$0" | base64 -d | tar xzf - -C "$STAGE" || fail "묶음을 풀지 못했습니다(파일이 잘렸는지 확인)."
mkdir -p "$WS/final_demo/backup_forza_full"
for f in particle_filter/particle_filter/particle_filter.py particle_filter/config/localize.yaml; do
  b="$WS/final_demo/backup_forza_full/$(basename "$f")"
  [ -f "$b" ] || cp "$WS/$f" "$b" || fail "$WS/$f 를 백업하지 못했습니다."
done
cp -r "$STAGE/race_stack/." "$WS/" || fail "파일을 $WS 에 복사하지 못했습니다."
chmod +x "$WS"/final_demo/*.sh
ln -sfn "$WS/final_demo" /home/misys/final_demo

echo "[2/4] berlin 지도와 12-11 배포 파일 확인"
if [ ! -f "$WS/stack_master/maps/berlin/global_waypoints.json" ]; then
  echo "      berlin 지도가 없어 함께 설치합니다."
  mkdir -p "$WS/stack_master/maps" && cp -r "$STAGE/maps/berlin" "$WS/stack_master/maps/" || fail "지도를 복사하지 못했습니다."
fi
EXTRA=
if ! grep -q session_restart_back_m "$WS/utilities/nodes/race_manager/config/race_manager_params.yaml" 2>/dev/null; then
  echo "      race manager 가 12-11 배포본(final_setting)이 아니어서 교수님 배포 파일 5개를 수정 없이 넣습니다."
  cp -r "$STAGE/final_setting/." "$WS/" || fail "final_setting 을 복사하지 못했습니다."
  EXTRA="race_manager stack_master"
fi
rm -rf "$STAGE"

echo "[3/4] particle_filter 빌드"
source /opt/ros/humble/setup.bash
cd "$WS" && colcon build --packages-select particle_filter $EXTRA || fail "빌드에 실패했습니다."

# "docker commit" keeps file times only to the second, and numba ties its caches to the exact time of the source
# file: an image made from this container would compile again on its first run (rehearsal r9_image: 0 laps, 3 of 3).
find "$WS" -name '*.py' -exec sh -c 'for f; do touch -c -d "@$(stat -c %Y "$f")" "$f"; done' _ {} + 2>/dev/null

echo "[4/4] 첫 실행 준비: 화면 없이 한 번 짧게 달려 numba 컴파일(시뮬레이터·주행 코드)을 끝냅니다. 2~5분 걸립니다."
# In a fresh container the simulator compiles its obstacle ray casting when the first obstacles appear and
# nearly stops for about 35 s; a car that starts then loses its localization. This dry run leaves the caches.
if [ -z "$SKIP_DRY_RUN" ]; then
  export ROS_DOMAIN_ID=87   # away from a stack that may be running next to this container
  unset DISPLAY WAYLAND_DISPLAY
  T=$(mktemp -d)
  waitfor() { for _ in $(seq "$3"); do grep -q "$1" "$2" 2>/dev/null && return 0; sleep 1; done; return 1; }
  dryfail() { bash "$WS/final_demo/stop.sh" quiet; tail -15 "$2"; fail "$1 (위 출력 참고)"; }
  bash "$WS/final_demo/1_stack.sh" > "$T/1.log" 2>&1 &
  waitfor '1/3' "$T/1.log" 300 || dryfail "시뮬레이터가 켜지지 않았습니다" "$T/1.log"
  PLOT=false RACE_LOG_DIR="$T/race" bash "$WS/final_demo/2_race.sh" 5 1 > "$T/2.log" 2>&1 &
  waitfor 'lap 0 \[' "$T/2.log" 180 || dryfail "race manager 가 켜지지 않았습니다" "$T/2.log"
  sleep 3
  bash "$WS/final_demo/3_drive.sh" > "$T/3.log" 2>&1 &
  waitfor 'predictor_ready controller' "$T/3.log" 600 || dryfail "주행 코드가 준비되지 않았습니다" "$T/3.log"
  sleep 30
  bash "$WS/final_demo/stop.sh" quiet
  [ "$(grep -c predictor_ready "$T/3.log")" -ge 3 ] || dryfail "주행 노드 셋이 모두 켜지지 않았습니다" "$T/3.log"
  rm -rf "$T"
fi

echo
echo "=================================================================="
echo " INSTALL_OK  설치가 끝났습니다."
echo " 실행 방법은 README.md 의 [레이스 스택 사용법] 을 따르세요."
echo "   터미널 1:  bash /home/misys/final_demo/1_stack.sh"
echo "   터미널 2:  bash /home/misys/final_demo/2_race.sh 장애물수"
echo "   터미널 3:  bash /home/misys/final_demo/3_drive.sh"
echo "=================================================================="
exit 0
__PAYLOAD__
