#include "kinematic_ackermann_mpc/mpc_problem.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace kinematic_ackermann_mpc
{

namespace
{
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kInf = 1e19;  // IPOPT 기본 nlp_*_bound_inf 값과 일치
}  // namespace

MpcProblem::MpcProblem(const VehicleParams & params, int N, double dt)
: params_(params), N_(N), dt_(dt)
{
  x_ref_.assign(N_ + 1, State{});
  x_init_.assign(N_ + 1, State{});
  u_init_.assign(N_, Control{});
  solution_x_.assign(N_ + 1, State{});
  solution_u_.assign(N_, Control{});
}

void MpcProblem::setProblem(
  const State & x0, const std::vector<State> & x_ref,
  const std::vector<State> & x_init, const std::vector<Control> & u_init)
{
  x0_ = x0;
  x_ref_ = x_ref;
  x_init_ = x_init;
  u_init_ = u_init;
}

bool MpcProblem::get_nlp_info(
  Ipopt::Index & n, Ipopt::Index & m, Ipopt::Index & nnz_jac_g,
  Ipopt::Index & nnz_h_lag, IndexStyleEnum & index_style)
{
  n = (N_ + 1) * kNumStates + N_ * kNumControls;
  m = N_ * kNumStates + (N_ + 1) * kNumAxles;

  // 동역학 제약 한 행당 X_k(5) + U_k(2) + X_{k+1}(자기 성분, 1) = 8 개 (안전한 상위집합).
  // 축 조향각 제약 한 행당 kappa_k(1) 만 의존.
  nnz_jac_g = N_ * kNumStates * 8 + (N_ + 1) * kNumAxles * 1;
  nnz_h_lag = 0;  // hessian_approximation=limited-memory 라 eval_h 는 호출되지 않음.
  index_style = TNLP::C_STYLE;
  return true;
}

bool MpcProblem::get_bounds_info(
  Ipopt::Index n, Ipopt::Number * x_l, Ipopt::Number * x_u,
  Ipopt::Index m, Ipopt::Number * g_l, Ipopt::Number * g_u)
{
  (void)n;
  (void)m;

  for (int k = 0; k <= N_; ++k) {
    for (int i = 0; i < kNumStates; ++i) {
      const int idx = xIndex(k, i);
      if (k == 0) {
        x_l[idx] = x_u[idx] = x0_[i];
        continue;
      }
      switch (i) {
        case 0:  // x
        case 1:  // y
        case 2:  // psi
          x_l[idx] = -kInf;
          x_u[idx] = kInf;
          break;
        case 3:  // v — TODO(v_min): 정지(v=0)를 막지 않도록 하한을 0으로 둔다.
          // vehicle_min_speed 는 "저속 제어가능 한계"라 하드 bound로 걸면 v=0이
          // 항상 infeasible 해진다 (issue/001 참고). 정지 로직은 MPC 밖에서 처리.
          x_l[idx] = 0.0;
          x_u[idx] = params_.v_max;
          break;
        case 4:  // kappa
          x_l[idx] = -params_.kappaMax();
          x_u[idx] = params_.kappaMax();
          break;
        default:
          break;
      }
    }
  }

  for (int k = 0; k < N_; ++k) {
    const int ia = uIndex(k, 0);
    const int ik = uIndex(k, 1);
    x_l[ia] = -params_.deceleration_max;
    x_u[ia] = params_.acceleration_max;
    x_l[ik] = -params_.steeringRateMaxRad();
    x_u[ik] = params_.steeringRateMaxRad();
  }

  for (int k = 0; k < N_; ++k) {
    for (int i = 0; i < kNumStates; ++i) {
      g_l[dynRow(k, i)] = 0.0;
      g_u[dynRow(k, i)] = 0.0;
    }
  }

  const auto offsets = params_.axleOffsets();
  for (int k = 0; k <= N_; ++k) {
    for (int a = 0; a < kNumAxles; ++a) {
      (void)offsets;
      g_l[axleRow(k, a)] = params_.axle_steer_limits[a].min_deg * kDegToRad;
      g_u[axleRow(k, a)] = params_.axle_steer_limits[a].max_deg * kDegToRad;
    }
  }

  return true;
}

bool MpcProblem::get_starting_point(
  Ipopt::Index n, bool init_x, Ipopt::Number * x, bool init_z, Ipopt::Number * z_L,
  Ipopt::Number * z_U, Ipopt::Index m, bool init_lambda, Ipopt::Number * lambda)
{
  (void)n;
  (void)m;
  (void)z_L;
  (void)z_U;
  (void)lambda;
  if (init_z || init_lambda) {
    return false;  // bound/lambda 초기값은 IPOPT 기본값 사용
  }
  if (!init_x) {
    return true;
  }

  for (int k = 0; k <= N_; ++k) {
    const State & xk = (k < static_cast<int>(x_init_.size())) ? x_init_[k] : x0_;
    for (int i = 0; i < kNumStates; ++i) {
      x[xIndex(k, i)] = xk[i];
    }
  }
  for (int k = 0; k < N_; ++k) {
    const Control & uk =
      (k < static_cast<int>(u_init_.size())) ? u_init_[k] : Control{0.0, 0.0};
    for (int i = 0; i < kNumControls; ++i) {
      x[uIndex(k, i)] = uk[i];
    }
  }
  return true;
}

bool MpcProblem::eval_f(
  Ipopt::Index n, const Ipopt::Number * x, bool new_x, Ipopt::Number & obj_value)
{
  (void)n;
  (void)new_x;
  obj_value = 0.0;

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
  for (int i = 0; i < kNumStates; ++i) {
    const double d = x[xIndex(N_, i)] - x_ref_[N_][i];
    obj_value += Qf_[i] * d * d;
  }
  return true;
}

bool MpcProblem::eval_grad_f(
  Ipopt::Index n, const Ipopt::Number * x, bool new_x, Ipopt::Number * grad_f)
{
  (void)new_x;
  std::fill(grad_f, grad_f + n, 0.0);

  for (int k = 0; k < N_; ++k) {
    for (int i = 0; i < kNumStates; ++i) {
      grad_f[xIndex(k, i)] = 2.0 * Q_[i] * (x[xIndex(k, i)] - x_ref_[k][i]);
    }
    for (int i = 0; i < kNumControls; ++i) {
      grad_f[uIndex(k, i)] = 2.0 * R_[i] * x[uIndex(k, i)];
    }
  }
  for (int i = 0; i < kNumStates; ++i) {
    grad_f[xIndex(N_, i)] = 2.0 * Qf_[i] * (x[xIndex(N_, i)] - x_ref_[N_][i]);
  }
  return true;
}

bool MpcProblem::eval_g(
  Ipopt::Index n, const Ipopt::Number * x, bool new_x, Ipopt::Index m, Ipopt::Number * g)
{
  (void)n;
  (void)new_x;
  (void)m;

  for (int k = 0; k < N_; ++k) {
    State xk{}, xk1{};
    Control uk{};
    for (int i = 0; i < kNumStates; ++i) {
      xk[i] = x[xIndex(k, i)];
      xk1[i] = x[xIndex(k + 1, i)];
    }
    for (int i = 0; i < kNumControls; ++i) {
      uk[i] = x[uIndex(k, i)];
    }
    const State x_next = rk4Step(xk, uk, dt_);
    for (int i = 0; i < kNumStates; ++i) {
      g[dynRow(k, i)] = xk1[i] - x_next[i];
    }
  }

  const auto offsets = params_.axleOffsets();
  for (int k = 0; k <= N_; ++k) {
    const double kappa_k = x[xIndex(k, 4)];
    for (int a = 0; a < kNumAxles; ++a) {
      g[axleRow(k, a)] = axleSteerAngle(offsets[a], kappa_k);
    }
  }
  return true;
}

bool MpcProblem::eval_jac_g(
  Ipopt::Index n, const Ipopt::Number * x, bool new_x, Ipopt::Index m,
  Ipopt::Index nele_jac, Ipopt::Index * iRow, Ipopt::Index * jCol, Ipopt::Number * values)
{
  (void)n;
  (void)m;

  if (values == nullptr) {
    int idx = 0;
    for (int k = 0; k < N_; ++k) {
      for (int i = 0; i < kNumStates; ++i) {
        const int row = dynRow(k, i);
        for (int j = 0; j < kNumStates; ++j) {
          iRow[idx] = row;
          jCol[idx] = xIndex(k, j);
          ++idx;
        }
        for (int j = 0; j < kNumControls; ++j) {
          iRow[idx] = row;
          jCol[idx] = uIndex(k, j);
          ++idx;
        }
        iRow[idx] = row;
        jCol[idx] = xIndex(k + 1, i);
        ++idx;
      }
    }
    for (int k = 0; k <= N_; ++k) {
      for (int a = 0; a < kNumAxles; ++a) {
        iRow[idx] = axleRow(k, a);
        jCol[idx] = xIndex(k, 4);
        ++idx;
      }
    }
    (void)nele_jac;
    return true;
  }

  // jacobian_approximation=finite-difference-values 사용 시 IPOPT 가 이 분기를
  // 호출하지 않는다 (구조만 사용). 방어적으로 0 채움.
  (void)x;
  (void)new_x;
  std::fill(values, values + nele_jac, 0.0);
  return true;
}

bool MpcProblem::eval_h(
  Ipopt::Index n, const Ipopt::Number * x, bool new_x, Ipopt::Number obj_factor,
  Ipopt::Index m, const Ipopt::Number * lambda, bool new_lambda, Ipopt::Index nele_hess,
  Ipopt::Index * iRow, Ipopt::Index * jCol, Ipopt::Number * values)
{
  // hessian_approximation=limited-memory 이므로 실제로 호출되지 않는다.
  (void)n;
  (void)x;
  (void)new_x;
  (void)obj_factor;
  (void)m;
  (void)lambda;
  (void)new_lambda;
  (void)nele_hess;
  (void)iRow;
  (void)jCol;
  (void)values;
  return true;
}

void MpcProblem::finalize_solution(
  Ipopt::SolverReturn status, Ipopt::Index n, const Ipopt::Number * x,
  const Ipopt::Number * z_L, const Ipopt::Number * z_U, Ipopt::Index m,
  const Ipopt::Number * g, const Ipopt::Number * lambda, Ipopt::Number obj_value,
  const Ipopt::IpoptData * ip_data, Ipopt::IpoptCalculatedQuantities * ip_cq)
{
  (void)n;
  (void)z_L;
  (void)z_U;
  (void)m;
  (void)g;
  (void)lambda;
  (void)obj_value;
  (void)ip_data;
  (void)ip_cq;

  for (int k = 0; k <= N_; ++k) {
    for (int i = 0; i < kNumStates; ++i) {
      solution_x_[k][i] = x[xIndex(k, i)];
    }
  }
  for (int k = 0; k < N_; ++k) {
    for (int i = 0; i < kNumControls; ++i) {
      solution_u_[k][i] = x[uIndex(k, i)];
    }
  }

  solve_succeeded_ =
    (status == Ipopt::SUCCESS || status == Ipopt::STOP_AT_ACCEPTABLE_POINT);
}

}  // namespace kinematic_ackermann_mpc
