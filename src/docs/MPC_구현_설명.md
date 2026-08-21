# 4축 독립조향 AGV Kinematic Ackermann MPC — 구현 설명

작성일: 2026-08-20
대상: `src/kinematic_ackermann_mpc` (ROS2 Humble C++ 패키지)

## 1. 개요

4축 독립조향, 2·3축 구동 AGV(애커먼 조향 기본 모드)에 대한 **기초 kinematic MPC**
구현이다. IPOPT(coinor-libipopt-dev)를 직접 연동한 ROS2 Humble C++ 패키지로 모델·
비용함수·제약조건을 구현한다 (acados는 쓰지 않음).

> 참고: 초기 개발 단계에서는 CasADi 기반 Python 프로토타입으로 모델·제약·비용함수를
> 먼저 검증했으나, 실제 사용은 이 C++/ROS2 패키지만으로 하기로 해 제거했다. 동일한
> 정식화가 이 패키지에 그대로 반영돼 있다.

## 2. 차량 모델

### 2.1 상태·입력

```
state   x = [x, y, psi, v, kappa]
control u = [a, kappa_dot]
```

- `x, y, psi`: CENTER 기준 위치·헤딩
- `v`: 종방향 속도 (2·3축 구동이 만드는 CENTER 속도)
- `kappa`: 곡률(1/회전반경) — 4개 축의 조향각을 대표하는 **공유 변수**
- `a`: 종방향 가속도, `kappa_dot`: 곡률 변화율(조향각속도에 대응하는 입력)

### 2.2 연속시간 동역학

```
x_dot     = v * cos(psi)
y_dot     = v * sin(psi)
psi_dot   = v * kappa
v_dot     = a
kappa_dot = kappa_dot   (제어입력 그대로)
```

이산화는 RK4 (4단계 Runge-Kutta), 제어주기 `dt`.

### 2.3 4축 조향각 ↔ 곡률

4개 축이 모두 독립 조향 가능하지만 애커먼 조향에서는 모든 축의 조향각이 공통 회전중심
(ICR) 하나로 수렴한다. CENTER 기준 거리 `l_i` 만큼 떨어진 축 `i`의 조향각은

```
delta_i = atan(l_i * kappa)
```

로 유도된다 ([docs/ACADO_Toolkit_분석.docx](ACADO_Toolkit_분석.docx) §7 "애커먼 조향 기하
관계식"). 즉 축별 조향각 4개를 각각 상태로 두는 대신 `kappa` 하나만 상태로 두고, 축별
각도는 필요할 때(제약조건 평가, 로깅) `atan(l_i * kappa)`로 파생시킨다 — 이 단순화가
이 "기초 뼈대"의 핵심이다.

축 위치는 `docs/차량 재원 값.txt`의 `l1, l2`에서 다음과 같이 구성한다 (**1·4축, 2·3축
대칭** — 사용자 확인 사항, 원본 파일에는 축4 위치가 명시돼 있지 않아 issue/001이 제안한
가정을 코드로 명문화했다):

```
l1 = vehicle_wheelbase_l1   (+4.65 m)
l2 = vehicle_wheelbase_l2   (+3.00 m)
l3 = -l2                    (-3.00 m)
l4 = -l1                    (-4.65 m)
```

## 3. 차량 재원 값 (SoT)과 placeholder

`docs/차량 재원 값.txt`가 유일한 SoT이며, **이 값을 복제하지 않고 그 파일에서 직접
로드**한다 (원본 파일 자체가 "파라미터를 노드별 yaml로 되돌리지 말 것"이라고 명시).
ROS2 파라미터로 `declare_parameter`하고, `launch/mpc_demo.launch.py`가 그 파일을 그대로
`--params-file`로 전달하는 방식이다.

원본 파일에 없는 값은 아래처럼 임시값(placeholder)으로 채웠고, 실측값이 확보되면
**이 값만 교체**하면 된다 (issue/001 제안 조치).

| 값 | 임시값 | 위치 |
|-|-|-|
|가속도 한계|0.3 m/s²|`vehicle_acceleration_max`가 0(미설정)일 때 `mpc_placeholder_acceleration_max_mps2` 파라미터로 폴백|
|감속도 한계|0.5 m/s²|위와 동일 (`vehicle_deceleration_max` → `mpc_placeholder_deceleration_max_mps2`)|
|조향각속도 한계|15 deg/s|원본에 해당 키 자체가 없음. `mpc_placeholder_steering_rate_max_degps` 파라미터|

축별 조향각 한계는 원본이 좌/우 비대칭(예: 1축 `[33.0, -27.4, 27.4, -33.0]` =
좌 max/min, 우 max/min)인데, 이 기초 뼈대는 축당 대표 조향각 하나(`kappa` 기반)만
다루므로 **좌/우 중 더 보수적인(좁은) 쪽을 대표값으로 사용**한다
(`max_deg = min(좌max, 우max)`, `min_deg = max(좌min, 우min)`). 실제 데이터상 1축=4축,
2축=3축 값이 각각 동일해 사용자가 말한 대칭과도 일치한다.

## 4. MPC 정식화 (NLP)

이 패키지가 매 제어주기 푸는 문제:

- **결정변수**: `X_0..X_N` (상태, 5×(N+1)), `U_0..U_{N-1}` (입력, 2×N) — multiple shooting
- **등호제약**: `X_{k+1} = RK4(X_k, U_k, dt)` (동역학, k=0..N-1)
- **초기상태**: `X_0 = x0` (변수 bound로 고정, 별도 제약 아님)
- **부등호제약**:
  - `0 <= v <= v_max`
  - `-kappa_max <= kappa <= kappa_max` (`kappa_max = 1/min_turn_radius`)
  - `-decel_max <= a <= accel_max`
  - `-rate_max <= kappa_dot <= rate_max`
  - 축별 `axle_min <= atan(l_i * kappa) <= axle_max` (i=1..4, 각 스텝)
- **비용함수** (기본 가중치, 전부 튜닝 전 임시값):

```
J = sum_{k=0}^{N-1} [ (X_k - Xref_k)^T Q (X_k - Xref_k) + U_k^T R U_k ]
    + (X_N - Xref_N)^T Qf (X_N - Xref_N)

Q  = diag(10, 10, 1, 1, 0)   # x, y, psi, v, kappa
R  = diag(0.1, 1.0)          # a, kappa_dot
Qf = diag(20, 20, 2, 1, 0)
```

### 4.1 `v_min` 을 하드 제약으로 걸지 않는 이유

`vehicle_min_speed`(0.5 m/s)는 "최소 **제어가능**(creep) 속도"이지 정지 금지가 아니다.
이걸 그대로 `v >= v_min`으로 걸면 `v=0`(정지)이 항상 infeasible해진다. 그래서
`0 <= v <= v_max`만 강제하고, 저속/정지 전환 로직은 MPC 밖(상태머신)의 몫으로 남겨뒀다
(코드 내 `TODO(v_min)` 주석 참조).

## 5. ROS2 C++ 패키지 (`src/kinematic_ackermann_mpc`)

IPOPT C++ API(`coinor-libipopt-dev`)를 직접 연동해 구현했다 (**acados는 쓰지 않았다** —
"NLP를 구성해 IPOPT에 넘기는" 부분을 손으로 짠 것).

| 파일 | 역할 |
|-|-|
|[kinematic_model.hpp](../kinematic_ackermann_mpc/include/kinematic_ackermann_mpc/kinematic_model.hpp)|연속시간 동역학, RK4, 축 조향각 계산 (순수 C++, 의존성 없음)|
|[vehicle_params.hpp](../kinematic_ackermann_mpc/include/kinematic_ackermann_mpc/vehicle_params.hpp)|SoT를 ROS2 파라미터로 선언·로드, placeholder 파라미터|
|[mpc_problem.hpp/.cpp](../kinematic_ackermann_mpc/src/mpc_problem.cpp)|`Ipopt::TNLP` 구현 — 목적함수/제약함수/희소구조 정의|
|[mpc_controller.hpp/.cpp](../kinematic_ackermann_mpc/src/mpc_controller.cpp)|`IpoptApplication` 래퍼, `solve()` 하나로 노출|
|[mpc_node.cpp](../kinematic_ackermann_mpc/src/mpc_node.cpp)|rclcpp 노드 — 데모 참조궤적 반복 solve, `mpc/cmd` 토픽 발행|
|[launch/mpc_demo.launch.py](../kinematic_ackermann_mpc/launch/mpc_demo.launch.py)|SoT 파일을 `--params-file`로 그대로 로드해 노드 실행|

### 5.1 `MpcProblem` (TNLP) 구현 메모

- 결정변수 인덱싱: `z = [X_0..X_N, U_0..U_{N-1}]` 를 1차원 배열로 펼침
  (`xIndex(k,i)`, `uIndex(k,i)` 헬퍼).
- **Jacobian**: `jacobian_approximation = finite-difference-values` 옵션으로 IPOPT가
  내부적으로 유한차분 근사한다. 우리는 **정확한 희소 구조(어떤 (row,col)이 0이 아닐 수
  있는지)만** 제공한다 — 동역학 제약 한 행당 `X_k(5) + U_k(2) + X_{k+1} 자기성분(1)` =
  8개, 축 제약 한 행당 `kappa_k` 1개. 값 자체는 IPOPT가 `eval_g`를 반복 호출해 근사하므로
  `eval_jac_g`의 값 채우기 분기는 실제로 호출되지 않는다.
- **Hessian**: `hessian_approximation = limited-memory` (L-BFGS 근사) 사용, `eval_h`는
  구현은 돼 있지만 호출되지 않는다.
- **TODO(성능)**: 지금은 유한차분/quasi-Newton이라 정확도·속도 면에서 최선이 아니다.
  실시간성이 필요해지면 analytic Jacobian(+선택적으로 exact Hessian)으로 교체 권장.

### 5.2 빌드 · 실행

사전 요구사항: `sudo apt install coinor-libipopt-dev` (IPOPT C++ 헤더 — 시스템에 CMake
config가 없어 pkg-config `ipopt.pc`로 탐색한다).

```bash
# 워크스페이스 루트(src/의 부모 디렉터리)에서
source /opt/ros/humble/setup.bash
colcon build --packages-select kinematic_ackermann_mpc
source install/setup.bash

# 직접 실행 (기본 파라미터값 사용)
ros2 run kinematic_ackermann_mpc kinematic_ackermann_mpc_node

# SoT 파일(docs/차량 재원 값.txt)을 --params-file로 로드해서 실행
ros2 launch kinematic_ackermann_mpc mpc_demo.launch.py
```

두 방식 모두 매 제어주기(`mpc_dt`, 기본 0.1s)마다 solve 결과를 `RCLCPP_INFO` 로그와
`mpc/cmd` (`std_msgs/Float64MultiArray`, `[a, kappa_dot]`) 토픽으로 낸다.

## 6. 알려진 단순화 · TODO 요약

코드 내 주석으로도 표시돼 있다.

1. **`v_min` 하드 제약 미적용** — §4.1 참조. 정지/저속 전환은 MPC 밖 로직 필요.
2. **좌/우 휠 조향각 차이 미반영** — 축당 대표 조향각 1개로 단순화. 실제 Ackermann
   좌우 차이까지 반영하려면 축별 2-휠 모델 확장 필요.
3. **가속도/감속도/조향각속도가 전부 임시값** — §3 표의 placeholder. 실측값 확보되면
   파라미터/상수만 교체.
4. **Jacobian이 유한차분** — 실시간 배치 전 analytic Jacobian 교체 권장.
5. **`mpc_node`가 실제 odometry/경로 대신 내부 데모 궤적을 사용** — 실차 연동 시
   `/odom` 구독, 상위 플래너의 참조경로 구독, 실제 액추에이터 명령 발행으로 교체 필요
   (액추에이터 인터페이스 자체가 아직 미정의 — [4축_독립조향_AGV_MPC_준비사항.docx](4축_독립조향_AGV_MPC_준비사항.docx)
   §4·§5 참고).

## 7. 참고 문서

- [MPC_개념_설명.md](MPC_개념_설명.md) — MPC 개념 자체를 처음 접한다면 먼저 읽을 것
- [MPC_C++_코드_상세설명.md](MPC_C++_코드_상세설명.md) — 함수/줄 단위 코드 설명
- [issue/001_차량_재원_값_MPC_충분성_검토.md](../issue/001_차량_재원_값_MPC_충분성_검토.md)
- [docs/차량 재원 값.txt](차량%20재원%20값.txt) — 차량 재원 SoT
- [docs/4축_독립조향_AGV_MPC_준비사항.docx](4축_독립조향_AGV_MPC_준비사항.docx)
- [docs/ACADO_Toolkit_분석.docx](ACADO_Toolkit_분석.docx)
