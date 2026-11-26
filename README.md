## Team Rules

### 1. 개발 환경

- 각자 컨테이너 안에서 개발하고, `~/forza_ws/race_stack`을 이 저장소와 연결해서 사용한다.
- 커밋은 본인 계정으로만 한다.
- `build/`, `install/`, `log/`, `.netrc`, rosbag, 영상 파일은 커밋하지 않는다 (`.gitignore`).

### 2. 브랜치

형식: `종류/이니셜-주제` (영문 소문자, 숫자, 하이픈만 사용)

| 종류 | 용도 | 예시 | main 병합 |
| --- | --- | --- | --- |
| `main` | 항상 빌드되고 완주하는 버전. 데모 영상과 도커는 여기서만 만든다 | `main` | 직접 push 금지 |
| `exp/` | 각자 일요일까지 실험한 알고리즘 | `exp/bgr-mpc` | 베이스로 선정된 1개만 P예정 |
| `feat/` | 새 기능, 알고리즘 개선 | `feat/bgr-obstacle-cost` | PR |
| `fix/` | 버그 수정 | `fix/bgr-steer-oscillation` | PR |
| `tune/` | 파라미터만 변경 | `tune/bgr-speed-profile` | PR (변경 전후 기록 필수) |
| `chore/` | 지도, 빌드 설정, .gitignore 등 부수 작업 | `chore/bgr-berlin-map` | PR |
| `docs/` | README, 설치 스크립트, 도커 | `docs/bgr-install-script` | PR |


- 브랜치 하나에는 주제 하나만 담는다.
- 새 브랜치는 항상 최신 main에서 만든다.


### 3. 커밋 메시지

형식: `타입: 무엇을 바꿨는지`

| 타입 | 언제 | 예시 |
| --- | --- | --- |
| `feat` | 새 기능, 알고리즘 | `feat(planner): MPC 비용함수에 장애물 거리 항 추가` |
| `fix` | 버그 수정 | `fix(controller): 저속에서 조향각 진동 수정` |
| `tune` | 파라미터 변경 | `tune(controller): 최대 속도 8.0→7.5` |
| `refactor` | 동작은 같고 구조만 정리 | `refactor(planner): 상태머신과 로컬 플래너 통합` |
| `chore` | 지도, 빌드, 설정, .gitignore | `chore(maps): berlin 평가 맵 추가` |
| `docs` | README, 주석, 설치 스크립트 | `docs: README 레이스 스택 사용법 작성` |


- 커밋 하나에는 변경 하나만 담는다. 여러 날 작업을 한 번에 몰아서 커밋하지 않는다.


### 4. Pull Request

- PR 제목은 커밋 메시지와 같은 형식으로 쓴다.
- PR 본문에는 다음을 적는다.
  - 무엇을 왜 바꿨는지
  - 공통 테스트 결과: 장애물 1, 3, 5개 각각의 best lap time과 lap count
- 리뷰어 1명이 24시간 안에 자기 컨테이너에서 직접 실행해 보고 승인한다. 최소한 장애물 3개 조건으로 1회 실행한다.
- 승인을 받으면 작성자가 직접 merge한다. merge 방식은 `Create a merge commit` 또는 `Rebase and merge`만 쓰고, squash merge는 쓰지 않는다(여러 커밋이 하나로 통합되는것 방지)
- merge된 브랜치만 삭제한다.
- pip나 apt 의존성이 늘었으면 설치 명령을 PR과 `install_final_demo.sh`에 함께 반영한다.

### 5. 채택되지 않은 브랜치

- 성능이 부족해 main에 들어가지 못한 `exp/`, `feat/` 브랜치도 삭제하지 않고 push해 둔다.
- 모든 브랜치 기록을 바탕으로 시도한 방법을 PPT에 추가할 예정

### 6. 코드 담당자 표기

- 직접 만들거나 수정한 함수 바로 위에 함수 이름과 담당자 이름을 한 줄로 적는다.
- 다른 사람이 만든 함수의 로직을 고쳤으면 `(수정: 이름)`을 덧붙인다. 주석만 고친 경우에는 덧붙이지 않는다.

```python
# compute_cost 함수 : 홍길동 담당
def compute_cost(self, traj, obstacles):
    ...

# check_collision 함수는 홍길동 담당 (수정: 김철수)
def check_collision(self, traj, obstacles):
    ...
```

### 7. 공통 테스트

- 맵: berlin
- 장애물: 1개, 3개, 5개
- run 길이: 최대 3분 또는 10바퀴
- seed: 조건마다 3개 이상
- 기록 항목: 날짜, 기록자, 브랜치, 커밋 해시, 장애물 수, seed, best lap time, lap count, 비고

### 8. 금지 사항

- 주행 중 Ground Truth 사용 (장애물 위치와 크기, 자차 포즈)
- 구간별 하드코딩 (특정 좌표나 웨이포인트 인덱스마다 파라미터를 바꾸는 것)
- 근거 없는 MUX 구조 (상황에 따라 여러 플래너나 제어기를 갈아 끼우는 것)
- F1Tenth Gym 시뮬레이터와 race manager 코드 수정