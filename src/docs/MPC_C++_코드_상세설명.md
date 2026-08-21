# `kinematic_ackermann_mpc` C++ 코드 상세 설명 — 줄 단위/함수 단위

작성일: 2026-08-20
대상: `src/kinematic_ackermann_mpc` (ROS2 Humble C++ 패키지)만 다룬다.
전체 설계 개요·차량 모델·placeholder 값은 [MPC_구현_설명.md](MPC_구현_설명.md)를 먼저 보는 걸
권장한다. 이 문서는 "MPC 알고리즘이 코드 상에서 실제로 어떻게 돌아가는지"에 집중한다.

## 0. 먼저: 전체 실행 흐름 한눈에

프로그램이 뜬 뒤 한 번의 "제어주기"가 어떻게 도는지가 이 코드의 핵심이다. 파일을 하나씩
보기 전에 순서를 먼저 잡아두자 ([mpc_node.cpp](../kinematic_ackermann_mpc/src/mpc_node.cpp)
가 진입점).

```
main()                                        [mpc_node.cpp:99]
 └─ MpcNode 생성                                [mpc_node.cpp:28]
     ├─ VehicleParams::declareAndLoad()         [vehicle_params.hpp:63]  ← 차량 재원 로드
     └─ MpcController 생성                      [mpc_controller.cpp:8]
         ├─ MpcProblem 생성 (NLP 정의 객체)       [mpc_problem.cpp:16]
         └─ IpoptApplication 생성+옵션 설정+Initialize()

 └─ rclcpp::spin() 시작 → dt(기본 0.1s)마다 onTimer() 반복 호출

onTimer()  (제어주기마다, 한 번 = "MPC 한 스텝")   [mpc_node.cpp:58]
 ├─ 참조궤적 x_ref 생성 (N+1개 미래 상태)           [mpc_node.cpp:60-69]
 ├─ MpcController::solve(현재상태, x_ref) 호출      [mpc_controller.cpp:25]
 │   ├─ MpcProblem::setProblem() 으로 문제 갱신     [mpc_controller.cpp:38]
 │   └─ app_->OptimizeTNLP(problem_) 호출          [mpc_controller.cpp:39]
 │       │  (아래는 IPOPT 라이브러리 내부가 우리 MpcProblem 의 함수들을
 │       │   여러 번 콜백으로 호출하는 부분 — §1 참고)
 │       ├─ get_nlp_info()      : 문제 크기(변수/제약 개수) 1회 질문
 │       ├─ get_bounds_info()   : 변수/제약의 상하한 1회 질문
 │       ├─ get_starting_point(): 초기 추정값 1회 질문
 │       └─ (반복) eval_f, eval_grad_f, eval_g, eval_jac_g 를 번갈아 호출하며
 │           내부 Newton step 으로 해를 갱신 — 수렴하면 종료
 │       └─ finalize_solution() : 최종(혹은 마지막) 해를 우리 객체에 저장
 ├─ result.u0 (이번 스텝에 실제로 적용할 [a, kappa_dot]) 를 mpc/cmd 로 publish
 └─ TODO: 지금은 실제 odom 대신 예측궤적의 1스텝 앞(result.x_pred[1])을 다음
     "현재상태"로 씀 — 폐루프 시뮬레이션을 흉내내는 데모용 코드
```

즉 **MPC의 핵심 아이디어("현재 상태에서 N스텝 앞을 내다보고 최적 제어열을 구한 뒤, 그
중 첫 번째 입력만 실제로 쓰고 다음 주기에 또 처음부터 다시 푼다" = receding horizon)** 가
바로 `onTimer()`가 매 `dt`마다 `solve()`를 통째로 다시 부르고, 그 결과의 `u0`만 쓰는
구조로 구현돼 있다.

`solve()` 자체는 "최적화 문제 하나를 IPOPT에게 넘기고 푸는" 일을 하고, 그 최적화 문제가
정확히 뭔지는 `MpcProblem`(TNLP)이 정의한다. 아래 §1부터 파일 순서대로 함수 단위로 본다.

## 1. `kinematic_model.hpp` — 차량이 어떻게 움직이는지(물리 모델)

가장 아래 레이어. 다른 모든 파일이 이 파일에 의존한다.

```cpp
constexpr int kNumStates = 5;    // x, y, psi, v, kappa
constexpr int kNumControls = 2;  // a, kappa_dot
constexpr int kNumAxles = 4;

using State = std::array<double, kNumStates>;
using Control = std::array<double, kNumControls>;
```
- 상태 5개, 입력 2개라는 이 숫자가 이후 모든 인덱싱 계산(`xIndex`, `uIndex` 등)의 기준이
  된다. `State`/`Control`은 그냥 `double` 5개/2개짜리 배열에 이름을 붙인 것.

```cpp
inline State continuousDynamics(const State & x, const Control & u)
{
  const double psi = x[2];
  const double v = x[3];
  const double kappa = x[4];
  const double a = u[0];
  const double kappa_dot = u[1];

  return State{
    v * std::cos(psi),   // x_dot
    v * std::sin(psi),   // y_dot
    v * kappa,           // psi_dot
    a,                   // v_dot
    kappa_dot,           // kappa_dot
  };
}
```
- 연속시간 미분방정식 `x_dot = f(x,u)` 그 자체. "지금 상태와 지금 입력이 주어지면 각
  상태가 얼마나 빠르게 변하는가"를 계산한다. 눈여겨볼 점: 반환값의 각 성분이 입력 `x,y`
  자체에는 의존하지 않는다(위치는 자기 자신의 미래에 영향을 주지 않음) — 이 사실이 나중에
  §3.5(Jacobian 구조)에서 왜 x,y 열(column)을 뺄 수 있었는지의 근거다(다만 이 코드는
  안전하게 넣어뒀다).

```cpp
inline State rk4Step(const State & x, const Control & u, double dt)
{
  const State k1 = continuousDynamics(x, u);
  const State k2 = continuousDynamics(addScaled(x, k1, dt / 2.0), u);
  const State k3 = continuousDynamics(addScaled(x, k2, dt / 2.0), u);
  const State k4 = continuousDynamics(addScaled(x, k3, dt), u);

  State x_next;
  for (int i = 0; i < kNumStates; ++i) {
    x_next[i] = x[i] + dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
  }
  return x_next;
}
```
- 연속시간 모델은 컴퓨터가 그대로 못 쓰니, "지금부터 `dt`초 뒤 상태가 뭐냐"로 이산화해야
  한다. RK4는 그 표준 방법 중 하나로, `continuousDynamics`를 (다른 지점에서) 4번 평가해
  가중평균 내는 것 — 오일러법(1번 평가)보다 훨씬 정확하다. **이 함수가 나중에 MPC의
  "동역학 제약조건"(§3.3 `eval_g`)에서 그대로 호출된다** — 즉 MPC가 "미래를 예측"하는 데
  쓰는 바로 그 계산이다.

```cpp
inline double axleSteerAngle(double l_i, double kappa)
{
  return std::atan(l_i * kappa);
}
```
- `kappa`(곡률, 1/회전반경) 하나로부터 축 `i`(CENTER로부터 거리 `l_i`)의 조향각을 구하는
  식. `kappa`가 상태에 있으므로, 축별 조향각은 상태가 아니라 **매번 이 식으로 계산해서
  제약을 건다** (§3.2 `axleRow`, §3.3 `eval_g`의 뒷부분, §3.4 `eval_jac_g`).

## 2. `vehicle_params.hpp` — 어떤 차량인지(숫자)

`kinematic_model.hpp`가 "물리 법칙"이라면 이 파일은 "그 법칙에 들어가는 상수"다.

```cpp
struct VehicleParams
{
  double l1, l2, l3, l4;              // §1의 l_i 4개
  double track_width, min_turn_radius;
  std::array<AxleSteerLimit, kNumAxles> axle_steer_limits{};
  double v_max, v_min;
  double acceleration_max, deceleration_max, steering_rate_max_deg;
  ...
  double kappaMax() const {return 1.0 / min_turn_radius;}
  double steeringRateMaxRad() const {return steering_rate_max_deg * M_PI / 180.0;}

  static VehicleParams declareAndLoad(rclcpp::Node & node) { ... }
};
```
- `kappaMax()`, `steeringRateMaxRad()`: 저장된 원본 단위(회전반경 m, 각속도 deg/s)를 MPC가
  실제로 쓰는 단위(곡률 1/m, rad/s)로 바꿔주는 변환 함수. `mpc_problem.cpp`의 제약 설정에서
  바로 이 값들이 쓰인다.

`declareAndLoad()` 안쪽 — ROS2 파라미터 시스템에서 값을 읽어오는 부분:
```cpp
p.l1 = node.declare_parameter<double>("vehicle_wheelbase_l1", 4.65);
p.l2 = node.declare_parameter<double>("vehicle_wheelbase_l2", 3.0);
p.l3 = -p.l2;
p.l4 = -p.l1;
```
- `declare_parameter(이름, 기본값)`: ROS2 노드가 그 이름의 파라미터를 쓴다고 등록하고, 만약
  launch가 `--params-file`로 값을 주입했으면 그 값을, 아니면 기본값을 리턴한다. `l3, l4`는
  파일에서 읽는 게 아니라 **여기서 대칭 가정으로 계산**한다 — 이게 사용자가 확인해준
  "1·4축, 2·3축 대칭"을 코드로 박아넣은 지점이다.

```cpp
for (int i = 0; i < kNumAxles; ++i) {
  const double l_max = wheel_deg[4 * i + 0];
  const double l_min = wheel_deg[4 * i + 1];
  const double r_max = wheel_deg[4 * i + 2];
  const double r_min = wheel_deg[4 * i + 3];
  p.axle_steer_limits[i] = AxleSteerLimit{std::min(l_max, r_max), std::max(l_min, r_min)};
}
```
- 원본 파일은 축마다 좌/우 바퀴의 max/min이 따로 있는데(4개 축 × 좌우 × max/min = 16개
  숫자), 이 코드는 축 1개당 **좌/우 중 더 좁은 쪽**을 골라 대표값 하나로 뭉갠다
  (`min(l_max,r_max)`, `max(l_min,r_min)`). 이게 §3.2에서 나오는 "축당 1개 부등식 제약"의
  근거다 — 정확한 좌/우 개별 모델이 아니라 보수적인 단순화.

```cpp
const double accel = node.declare_parameter<double>("vehicle_acceleration_max", 0.0);
...
p.acceleration_max = node.declare_parameter<double>(
  "mpc_placeholder_acceleration_max_mps2",
  accel > 0.0 ? accel : kPlaceholderAccelerationMaxMps2);
```
- 원본 SoT 파일의 `vehicle_acceleration_max`가 `0.0`(미설정 마커)이면, 이 패키지 전용
  placeholder 파라미터(`mpc_placeholder_acceleration_max_mps2`, 기본 0.3)로 대체한다.
  실측값이 생기면 원본 파일의 `vehicle_acceleration_max`를 채우기만 하면 이 로직이 자동으로
  그 값을 쓰게 된다.

## 3. `mpc_problem.hpp/.cpp` — "최적화 문제가 정확히 뭔지" 정의

**이 파일이 이 코드베이스에서 가장 중요하다.** IPOPT는 범용 solver라서 우리 문제를 몰라도
되고, 대신 `Ipopt::TNLP`라는 인터페이스(함수 묶음)를 우리가 구현해서 "문제가 뭔지"를
IPOPT에게 알려줘야 한다. IPOPT는 이 함수들을 필요할 때마다 콜백으로 호출한다.

### 3.1 결정변수를 1차원 배열에 펼치기 (인덱싱)

IPOPT는 "그냥 실수 배열 `x[0..n-1]`을 최적화해줘"라는 인터페이스만 안다. 우리가 다루는
"상태 시퀀스 X_0..X_N, 입력 시퀀스 U_0..U_{N-1}"이라는 구조는 그 배열 안에 우리가 정한
규칙으로 펼쳐(flatten) 넣어야 한다.

```cpp
int xIndex(int k, int i) const {return k * kNumStates + i;}
int uIndex(int k, int i) const {return (N_ + 1) * kNumStates + k * kNumControls + i;}
```
- `xIndex(k, i)`: k번째 미래 스텝의 상태벡터 중 i번째 성분(`x,y,psi,v,kappa` 중 하나)이
  배열의 몇 번 인덱스에 있는지. 예를 들어 N=20이면 `X_0`은 인덱스 0~4, `X_1`은 5~9, ...,
  `X_20`은 100~104를 차지한다.
- `uIndex(k, i)`: 상태 전체(`(N_+1)*5`개)가 배열 앞쪽을 다 차지한 **뒤**, 그다음부터
  입력들이 온다. N=20이면 상태가 105개(0~104)를 쓰고, `U_0`은 105~106, `U_1`은 107~108, ...
- 전체 변수 개수 `n = (N+1)*5 + N*2` — `get_nlp_info()`의 `n = ...` 줄이 바로 이 식이다.

```cpp
int dynRow(int k, int i) const {return k * kNumStates + i;}
int axleRow(int k, int a) const {return N_ * kNumStates + k * kNumAxles + a;}
```
- 제약함수 `g(x)`도 마찬가지로 1차원 배열이라, 어떤 제약이 몇 번 행(row)인지 정하는
  헬퍼. 동역학 제약(`N_ * 5`개)이 앞쪽, 축 조향각 제약(`(N_+1) * 4`개)이 그 뒤에 온다.
  총 제약 개수 `m = N_*5 + (N_+1)*4` — `get_nlp_info()`의 `m = ...` 줄.

### 3.2 `get_nlp_info` — "문제 크기가 얼마나 되냐"

```cpp
n = (N_ + 1) * kNumStates + N_ * kNumControls;
m = N_ * kNumStates + (N_ + 1) * kNumAxles;
nnz_jac_g = N_ * kNumStates * 8 + (N_ + 1) * kNumAxles * 1;
nnz_h_lag = 0;
index_style = TNLP::C_STYLE;
```
- IPOPT가 메모리를 얼마나 할당해야 하는지 미리 물어보는 첫 콜백. `n`=변수 개수,
  `m`=제약 개수는 §3.1에서 유도됨.
- `nnz_jac_g`: 제약의 야코비안(Jacobian, 각 제약을 각 변수로 미분한 행렬)에서 "0이 아닐 수
  있는 자리"가 몇 개인지. 동역학 제약 한 줄은 `X_k`(5개) + `U_k`(2개) + 자기 짝 `X_{k+1}`의
  같은 성분(1개) = 8개 변수에 의존한다고 보수적으로 잡음(실제로는 x,y는 영향 없어서 더
  적어도 되지만, 안전하게 상위집합으로 잡았다 — 주석 참고). 축 제약 한 줄은 `kappa_k` 딱
  1개에만 의존.
- `nnz_h_lag = 0`: 헤시안(2차 미분)은 우리가 직접 안 준다 — `hessian_approximation =
  limited-memory`(§4) 옵션으로 IPOPT가 근사하기 때문에 `eval_h`가 실제로는 안 불린다.

### 3.3 `get_bounds_info` — "변수/제약의 상하한이 뭐냐" (제약조건의 실제 구현부)

이 함수가 **issue/001에서 말한 제약조건들이 실제로 숫자로 박히는 곳**이다.

```cpp
if (k == 0) {
  x_l[idx] = x_u[idx] = x0_[i];
  continue;
}
```
- **k=0(현재 시점)의 상태는 상한=하한=현재 실제 상태값** 으로 고정. 이게 "초기상태
  제약"이다 — 별도 등식 제약을 만드는 대신, "이 변수는 이 값 하나로만 움직일 수 있다"는
  bound로 표현하는 흔한 트릭이다(제약 개수를 줄여줌).

```cpp
case 3:  // v
  x_l[idx] = 0.0;
  x_u[idx] = params_.v_max;
  break;
case 4:  // kappa
  x_l[idx] = -params_.kappaMax();
  x_u[idx] = params_.kappaMax();
  break;
```
- 속도는 `[0, v_max]`, 곡률은 `[-1/R_min, +1/R_min]` (회전반경 제약을 곡률로 변환한 것) —
  이게 issue/001이 "충분하다"고 했던 항목(회전반경, 최대속도)이 실제로 적용된 지점.
- `v` 하한을 `vehicle_min_speed`가 아니라 `0.0`으로 둔 이유는 코드 주석에도, 설계 문서
  §4.1에도 적어뒀다 — `v_min`을 하한으로 걸면 정지가 항상 infeasible해지기 때문.

```cpp
x_l[ia] = -params_.deceleration_max;
x_u[ia] = params_.acceleration_max;
x_l[ik] = -params_.steeringRateMaxRad();
x_u[ik] = params_.steeringRateMaxRad();
```
- 입력(가속도 `a`, 곡률변화율 `kappa_dot`)의 bound. `kappa_dot`을 곡률의 변화율로 제약하는
  게 issue/001이 지적한 "조향각속도 제약(Δu constraint)"에 대응한다 — 정확히는 조향각이
  아니라 곡률의 변화율이지만, 축별 조향각은 곡률의 단조함수라 곡률 변화가 느리면 조향각
  변화도 느려진다.

```cpp
for (int k = 0; k < N_; ++k) {
  for (int i = 0; i < kNumStates; ++i) {
    g_l[dynRow(k, i)] = 0.0;
    g_u[dynRow(k, i)] = 0.0;
  }
}
```
- 동역학 제약의 상하한을 **둘 다 0**으로 둠 = 등식 제약(`g == 0`)이라는 뜻. `g` 자체가
  뭔지는 `eval_g`(§3.3.1)에서 "다음 상태 - RK4로 예측한 다음 상태"로 계산되므로, 이
  bound와 합쳐지면 "다음 상태는 반드시 RK4 예측과 정확히 같아야 한다" = 동역학을 만족하며
  움직여야 한다는 물리적 제약이 완성된다.

```cpp
g_l[axleRow(k, a)] = params_.axle_steer_limits[a].min_deg * kDegToRad;
g_u[axleRow(k, a)] = params_.axle_steer_limits[a].max_deg * kDegToRad;
```
- 축별 조향각 제약의 실제 상하한. `eval_g`가 `atan(l_a * kappa_k)`를 계산해 넣으므로, 이
  bound와 합쳐지면 "매 스텝, 모든 축의 유도된 조향각이 하드웨어 한계 안에 있어야 한다"는
  제약이 완성된다.

### 3.3.1 `eval_g` — "제약함수의 현재 값" (동역학을 실제로 계산하는 곳)

```cpp
const State x_next = rk4Step(xk, uk, dt_);
for (int i = 0; i < kNumStates; ++i) {
  g[dynRow(k, i)] = xk1[i] - x_next[i];
}
```
- IPOPT가 지금 후보로 들고 있는 변수값(`x` 배열, 즉 어떤 `X_k, U_k` 조합)에 대해, "1단계
  §1의 `rk4Step`으로 예측한 다음 상태"와 "변수 배열에서 실제로 잡혀있는 `X_{k+1}`"의 차이를
  계산한다. `get_bounds_info`가 이 값을 0으로 강제하므로, IPOPT는 이 차이가 0이 되는 방향
  으로(=물리적으로 타당한 궤적이 되도록) 해를 밀어간다.

```cpp
const double kappa_k = x[xIndex(k, 4)];
for (int a = 0; a < kNumAxles; ++a) {
  g[axleRow(k, a)] = axleSteerAngle(offsets[a], kappa_k);
}
```
- 매 스텝의 `kappa`로부터 4개 축의 조향각을 계산해 제약 값으로 채움. `get_bounds_info`가
  건 상하한과 합쳐져 "조향각 한계 준수"가 완성된다.

### 3.4 `eval_f` / `eval_grad_f` — 비용함수 (뭘 최소화하려는가)

```cpp
for (int k = 0; k < N_; ++k) {
  for (int i = 0; i < kNumStates; ++i) {
    const double d = x[xIndex(k, i)] - x_ref_[k][i];
    obj_value += Q_[i] * d * d;
  }
  for (int i = 0; i < kNumControls; ++i) {
    const double u = x[uIndex(k, i)];
    obj_value += R_[i] * u * u;
  }
}
```
- "참조궤적과의 오차 제곱(가중치 `Q_`)" + "입력 크기 제곱(가중치 `R_`)"을 전체 horizon에
  대해 더함 — 표준 LQ(선형-이차) 형태 비용함수. `Q_`가 크면 경로추종을 더 중시하고,
  `R_`이 크면 입력을 아끼는(부드러운 제어) 쪽을 중시한다. 지금 값(`mpc_problem.hpp:88-90`)
  은 튜닝 전 임시값.
- 루프 밖의 마지막 블록(`Qf_` 사용)은 마지막 스텝(`X_N`)에 대한 종단비용 — horizon 끝에서
  참조궤적을 특히 더 잘 맞추도록 가중치를 더 준다(기본값이 `Q_`보다 큼).

```cpp
grad_f[xIndex(k, i)] = 2.0 * Q_[i] * (x[xIndex(k, i)] - x_ref_[k][i]);
grad_f[uIndex(k, i)] = 2.0 * R_[i] * x[uIndex(k, i)];
```
- `eval_f`가 "값"이라면 이건 "기울기"(각 변수를 조금 바꾸면 비용이 얼마나 바뀌는지) —
  IPOPT의 Newton-류 반복이 이 기울기를 따라 해를 갱신한다. 비용함수가 순수 이차식이라
  기울기를 손으로 정확하게 계산할 수 있어서(자동미분 없이), 이 함수는 **정확한 값**을
  준다 — 반면 §3.5의 제약 야코비안은 유한차분 근사에 맡긴다는 점이 비대칭적인 설계다.

### 3.5 `eval_jac_g` — 제약의 야코비안 (구조만 정확하게, 값은 IPOPT가 근사)

```cpp
if (values == nullptr) {
  // ... iRow[idx], jCol[idx] 채우기 ...
  return true;
}
// values != nullptr 인 분기 — finite-difference 모드에서는 호출 안 됨
std::fill(values, values + nele_jac, 0.0);
return true;
```
- IPOPT는 이 함수를 **두 가지 목적**으로 부른다: (1) `values == nullptr`일 때는 "0이 아닐
  수 있는 자리가 어디냐"(희소 구조)만 묻는 것 — 이때 우리는 `iRow`/`jCol` 배열을 채운다.
  (2) `values`가 실제 배열일 때는 "그 자리의 실제 미분값을 채워달라"는 것인데, 우리
  `MpcController`가 `jacobian_approximation = finite-difference-values`를 켜놨기 때문에
  **IPOPT는 이 분기를 실제로는 호출하지 않고**, 대신 `eval_g`를 변수마다 살짝 흔들어가며
  여러 번 호출해서 미분값을 수치적으로 근사한다. 그래서 이 분기는 방어적으로 0만 채워둔
  것 — 논리적으로 중요하지 않다.
- 구조를 채우는 부분(§3.1의 `dynRow`/`axleRow` 인덱싱과 §3.2의 nnz 계산이 여기서 실제
  배열로 구체화됨)이 실제로 중요하다 — 여기서 빠뜨린 의존관계가 있으면 IPOPT가 잘못된
  결과를 낼 수 있다(반대로 있지도 않은 의존관계를 넣는 건 느려질 뿐 안전함 — 이 코드가
  택한 방식).

### 3.6 `eval_h` — 헤시안 (사실상 미사용)

`hessian_approximation = limited-memory`라 IPOPT가 이 함수를 호출하지 않는다. `TNLP`가
순수가상함수로 요구하니 구현은 있지만 몸통이 비어있다 — "정말 아무것도 안 한다"가 맞다.

### 3.7 `finalize_solution` — 풀이가 끝났을 때

```cpp
for (int k = 0; k <= N_; ++k) {
  for (int i = 0; i < kNumStates; ++i) {
    solution_x_[k][i] = x[xIndex(k, i)];
  }
}
...
solve_succeeded_ = (status == Ipopt::SUCCESS || status == Ipopt::STOP_AT_ACCEPTABLE_POINT);
```
- IPOPT가 반복을 끝내면(수렴했든, 실패했든) 마지막으로 딱 한 번 불러주는 콜백. 1차원
  배열(`x`)로 돌아온 최종 해를 다시 `State`/`Control` 벡터 형태로 "펼쳐서" 멤버 변수에
  저장한다 — §3.1에서 flatten한 걸 여기서 unflatten하는 대응 관계.
- `status`가 완전 성공(`SUCCESS`)이거나 "허용 가능한 지점에서 멈춤"
  (`STOP_AT_ACCEPTABLE_POINT`)이면 성공으로 간주. 그 외(제약을 만족하는 해를 못 찾음,
  반복 한계 초과 등)는 실패로 표시되고, `mpc_controller.cpp`의 `solve()`가 이 실패
  여부를 그대로 `MpcResult::success`에 넘긴다.

## 4. `mpc_controller.hpp/.cpp` — IPOPT를 실제로 돌리는 얇은 래퍼

```cpp
app_ = IpoptApplicationFactory();
app_->Options()->SetStringValue("jacobian_approximation", "finite-difference-values");
app_->Options()->SetStringValue("hessian_approximation", "limited-memory");
app_->Options()->SetIntegerValue("print_level", 0);
app_->Options()->SetStringValue("sb", "yes");
const Ipopt::ApplicationReturnStatus init_status = app_->Initialize();
```
- `IpoptApplication` 객체를 하나 만들고, §3.5/§3.6에서 설명한 근사 옵션들을 여기서
  실제로 켠다. `Initialize()`는 IPOPT 내부 설정을 확정하는 1회성 준비 단계 — 생성자에서
  한 번만 하고, 이후 `solve()`는 이 객체를 재사용한다(매번 새로 만들지 않음 — 반복
  호출에 더 저렴하다).

```cpp
MpcResult MpcController::solve(
  const State & x0, const std::vector<State> & x_ref,
  const std::vector<State> & x_init, const std::vector<Control> & u_init)
{
  ...(초기추정값 없으면 x0를 N+1번 복제, u_init 없으면 0으로)...
  problem_->setProblem(x0, x_ref, init_x, init_u);
  app_->OptimizeTNLP(problem_);

  MpcResult result;
  result.success = problem_->solveSucceeded();
  result.x_pred = problem_->solutionX();
  result.u_pred = problem_->solutionU();
  result.u0 = result.u_pred.empty() ? Control{0.0, 0.0} : result.u_pred.front();
  return result;
}
```
- `solve()`가 이 패키지에서 "MPC 한 스텝을 풀어라"의 공개 인터페이스다. 실제로 하는 일은
  세 가지뿐: ① `problem_`(§3)에 이번 스텝의 문제(현재상태, 참조궤적, 초기추정)를 채워
  넣고, ② `OptimizeTNLP`로 IPOPT를 돌리고(§0의 콜백 시퀀스가 여기서 전부 일어남), ③
  풀린 결과에서 **첫 번째 입력(`u_pred.front()`)만 뽑아 `u0`로 리턴**한다.
- 마지막 줄이 MPC의 "receding horizon" 본질이다 — N스텝 전체를 계획하지만 실제로
  쓰는 건 첫 스텝뿐이고, 나머지(`x_pred`, `u_pred` 전체)는 다음 워밍스타트나 디버깅/로깅
  용으로만 쓴다.

## 5. `mpc_node.cpp` — ROS2 노드로 감싸기 (§0과 함께 읽을 것)

```cpp
controller_ = std::make_unique<MpcController>(params, N, dt);
state_ = State{0.0, 0.0, 0.0, v_ref, kappa_ref};
cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("mpc/cmd", 10);
timer_ = create_wall_timer(
  std::chrono::duration<double>(dt), std::bind(&MpcNode::onTimer, this));
```
- 노드 생성 시 컨트롤러를 한 번 만들고(`IpoptApplication` 준비 포함, 시간이 좀 걸림),
  `dt`초마다 `onTimer()`를 부르는 타이머를 건다 — 이게 "제어주기마다 MPC를 다시 푼다"는
  실시간 루프의 실체다.

```cpp
std::vector<State> x_ref(controller_->horizon() + 1);
State ref = state_;
for (auto & r : x_ref) {
  r = ref;
  ref[2] += v_ref_ * kappa_ref_ * controller_->dt();
  ref[0] += v_ref_ * std::cos(ref[2]) * controller_->dt();
  ref[1] += v_ref_ * std::sin(ref[2]) * controller_->dt();
  ref[3] = v_ref_;
  ref[4] = kappa_ref_;
}
```
- 지금은 실제 경로계획기가 없으니, "일정한 속도(`v_ref_`)와 일정한 곡률(`kappa_ref_`)로
  가는 완만한 좌회전"을 그 자리에서 오일러 적분해 N+1개의 미래 참조점을 만든다 — 이게
  `MpcController::solve()`에 넘어가는 `x_ref`다. **실차 연동 시 여기를 상위 플래너가 주는
  실제 참조경로로 바꿔야 한다** (파일 상단 TODO).

```cpp
const auto result = controller_->solve(state_, x_ref);
std_msgs::msg::Float64MultiArray msg;
msg.data = {result.u0[0], result.u0[1]};
cmd_pub_->publish(msg);
```
- §4에서 만든 `solve()`를 호출하고, 그 결과의 `u0`(=`[a, kappa_dot]`)을 토픽으로 낸다 —
  이게 "이번 제어주기에 실제로 액추에이터에 내려갈 명령"이다(지금은 실제 액추에이터
  인터페이스가 없어 로그+토픽만).

```cpp
if (result.success && result.x_pred.size() > 1) {
  state_ = result.x_pred[1];
}
```
- **지금 상태를 다음 주기의 "현재 상태"로 갱신하는 부분인데, 실제 센서 피드백이 아니라
  방금 IPOPT가 예측한 궤적의 1스텝 뒤 값을 그대로 가져다 쓴다.** 이건 폐루프 제어가
  아니라 "모델이 정확하다고 가정한 개루프 시뮬레이션"이다 — 데모/빌드 확인용 단순화이고,
  실차에서는 반드시 `/odom` 등 실제 상태추정값으로 교체해야 한다(파일 상단 TODO, §7 요약
  문서 항목 5).

## 6. 한 번의 solve() 안에서 IPOPT가 실제로 몇 번 반복하는지

콘솔 로그의 `solve success=1 u0=[a=0.001, kappa_dot=0.023]` 같은 줄 하나가 나오기까지,
내부적으로는 IPOPT가 (보통) 수십 회 미만의 내부 반복(iteration)을 돈다. 매 반복마다:

1. 현재 후보해에서 `eval_f`(비용), `eval_grad_f`(비용 기울기), `eval_g`(제약값)를 계산
2. `jacobian_approximation=finite-difference-values` 옵션 때문에, 제약 야코비안이
   필요하면 IPOPT가 변수들을 하나씩 살짝 흔들어 `eval_g`를 추가로 여러 번 호출해 수치
   미분을 근사
3. 이 정보로 "제약을 만족하며 비용을 줄이는" 다음 후보해를 계산(내부 KKT 시스템을
   `hessian_approximation=limited-memory`로 근사된 헤시안과 함께 품)
4. 수렴 판정(비용/제약 변화가 충분히 작아짐) — 만족하면 종료, 아니면 1로 돌아감

이 반복이 끝나야 `OptimizeTNLP()` 호출이 리턴하고, `finalize_solution()`이 마지막으로
한 번 불려 결과가 저장된다. 즉 **`onTimer()`가 부르는 `solve()` 한 번 = 이 수십 회 반복
전체**이고, 그 안에서 우리가 짠 `MpcProblem`의 함수들이 실제 "물리 법칙/제약/비용"을
IPOPT에게 계속 알려주는 역할을 한다.

## 7. 참고

- 전체 설계·모델·placeholder 값 요약: [MPC_구현_설명.md](MPC_구현_설명.md)
- MPC 개념 자체가 헷갈린다면: [MPC_개념_설명.md](MPC_개념_설명.md)
