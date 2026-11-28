# EL 추가 의존성

| 패키지 | 사용처 | 컨테이너에서 확인된 버전 | 설치 명령 (도커 이미지 재현용) |
|---|---|---|---|
| osqp | el_unified_planner (MPC QP 솔버) | 1.1.3 (`/usr/local/lib/python3.10/dist-packages`) | `pip3 install osqp==1.1.3` |
| scipy | el_unified_planner (sparse 행렬, CubicHermiteSpline) | 1.15.3 (`/usr/local`), 1.8.0 (apt) | 기존 이미지에 포함 |
| numpy | el_unified_planner | 1.24.4 (`~/.local`), 1.26.4 (`/usr/local`) | 기존 이미지에 포함 |

- 새로 설치한 패키지는 없다 (2026-11-26 기준, 컨테이너에 이미 설치되어 있던 버전을 사용).
- osqp 1.x API(`OSQP().setup/update/solve`, `res.info.status`)를 사용한다. 0.6.x에서도 같은 호출로 동작하도록 설정 키는 `verbose, eps_abs, eps_rel, max_iter`만 쓴다.
