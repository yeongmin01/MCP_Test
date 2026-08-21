// 4축 독립조향 AGV 의 기초 kinematic Ackermann 모델.
//
// 정식화:
//   state x   = [x, y, psi, v, kappa]
//   control u = [a, kappa_dot]
//   delta_i(kappa) = atan(l_i * kappa)   (축 i 의 조향각, CENTER 기준 거리 l_i)
//
// 자세한 유도 배경은 docs/ACADO_Toolkit_분석.docx §7 및
// docs/MPC_개념_설명.md, docs/MPC_C++_코드_상세설명.md 참조.
#pragma once

#include <array>
#include <cmath>

namespace kinematic_ackermann_mpc
{

constexpr int kNumStates = 5;    // x, y, psi, v, kappa
constexpr int kNumControls = 2;  // a, kappa_dot
constexpr int kNumAxles = 4;

using State = std::array<double, kNumStates>;
using Control = std::array<double, kNumControls>;

inline State continuousDynamics(const State & x, const Control & u)
{
  const double psi = x[2];
  const double v = x[3];
  const double kappa = x[4];
  const double a = u[0];
  const double kappa_dot = u[1];

  return State{
    v * std::cos(psi),
    v * std::sin(psi),
    v * kappa,
    a,
    kappa_dot,
  };
}

inline State addScaled(const State & a, const State & b, double scale)
{
  State out;
  for (int i = 0; i < kNumStates; ++i) {
    out[i] = a[i] + scale * b[i];
  }
  return out;
}

// RK4 이산화.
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

inline double axleSteerAngle(double l_i, double kappa)
{
  return std::atan(l_i * kappa);
}

}  // namespace kinematic_ackermann_mpc
