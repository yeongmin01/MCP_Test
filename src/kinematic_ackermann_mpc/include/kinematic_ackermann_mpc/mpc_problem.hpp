// IPOPT TNLP 정식화 — multiple-shooting NLP 를 IPOPT C++ API(coinor-libipopt-dev)로
// 직접 작성한 것.
//
// 결정변수 z = [X_0..X_N, U_0..U_{N-1}] (X_k: 5, U_k: 2).
// 등호제약: X_{k+1} - RK4(X_k, U_k, dt) = 0        (k = 0..N-1, 5개씩)
// 부등호제약: axle_min <= atan(l_a * kappa_k) <= axle_max  (k = 0..N, 축 4개)
// 초기상태는 별도 제약이 아니라 X_0 의 변수 bound 를 x0 로 고정해 표현한다.
//
// 성능/정확도 참고 (TODO): 이 뼈대는 eval_jac_g 의 실제 값 채우기를 생략하고
// IPOPT 옵션 jacobian_approximation=finite-difference-values 로 근사한다
// (구조/희소패턴만 정확하면 됨). 실시간 성능이 필요해지면 analytic Jacobian +
// exact Hessian 으로 교체 (TODO).
#pragma once

#include <vector>

#include "IpTNLP.hpp"
#include "kinematic_ackermann_mpc/kinematic_model.hpp"
#include "kinematic_ackermann_mpc/vehicle_params.hpp"

namespace kinematic_ackermann_mpc
{

class MpcProblem : public Ipopt::TNLP
{
public:
  MpcProblem(const VehicleParams & params, int N, double dt);

  // 매 solve() 호출 전에 이걸로 문제를 갱신한다.
  void setProblem(
    const State & x0, const std::vector<State> & x_ref,
    const std::vector<State> & x_init, const std::vector<Control> & u_init);

  const std::vector<State> & solutionX() const {return solution_x_;}
  const std::vector<Control> & solutionU() const {return solution_u_;}
  bool solveSucceeded() const {return solve_succeeded_;}

  // ── Ipopt::TNLP interface ──────────────────────────────────
  bool get_nlp_info(
    Ipopt::Index & n, Ipopt::Index & m, Ipopt::Index & nnz_jac_g,
    Ipopt::Index & nnz_h_lag, IndexStyleEnum & index_style) override;

  bool get_bounds_info(
    Ipopt::Index n, Ipopt::Number * x_l, Ipopt::Number * x_u,
    Ipopt::Index m, Ipopt::Number * g_l, Ipopt::Number * g_u) override;

  bool get_starting_point(
    Ipopt::Index n, bool init_x, Ipopt::Number * x, bool init_z, Ipopt::Number * z_L,
    Ipopt::Number * z_U, Ipopt::Index m, bool init_lambda, Ipopt::Number * lambda) override;

  bool eval_f(
    Ipopt::Index n, const Ipopt::Number * x, bool new_x, Ipopt::Number & obj_value) override;

  bool eval_grad_f(
    Ipopt::Index n, const Ipopt::Number * x, bool new_x, Ipopt::Number * grad_f) override;

  bool eval_g(
    Ipopt::Index n, const Ipopt::Number * x, bool new_x, Ipopt::Index m,
    Ipopt::Number * g) override;

  bool eval_jac_g(
    Ipopt::Index n, const Ipopt::Number * x, bool new_x, Ipopt::Index m,
    Ipopt::Index nele_jac, Ipopt::Index * iRow, Ipopt::Index * jCol,
    Ipopt::Number * values) override;

  bool eval_h(
    Ipopt::Index n, const Ipopt::Number * x, bool new_x, Ipopt::Number obj_factor,
    Ipopt::Index m, const Ipopt::Number * lambda, bool new_lambda, Ipopt::Index nele_hess,
    Ipopt::Index * iRow, Ipopt::Index * jCol, Ipopt::Number * values) override;

  void finalize_solution(
    Ipopt::SolverReturn status, Ipopt::Index n, const Ipopt::Number * x,
    const Ipopt::Number * z_L, const Ipopt::Number * z_U, Ipopt::Index m,
    const Ipopt::Number * g, const Ipopt::Number * lambda, Ipopt::Number obj_value,
    const Ipopt::IpoptData * ip_data, Ipopt::IpoptCalculatedQuantities * ip_cq) override;

private:
  int xIndex(int k, int i) const {return k * kNumStates + i;}
  int uIndex(int k, int i) const {return (N_ + 1) * kNumStates + k * kNumControls + i;}
  int dynRow(int k, int i) const {return k * kNumStates + i;}
  int axleRow(int k, int a) const {return N_ * kNumStates + k * kNumAxles + a;}

  const VehicleParams params_;
  const int N_;
  const double dt_;

  // 비용함수 가중치 (대각) — TODO: 시뮬레이션 기반 튜닝.
  std::array<double, kNumStates> Q_{10.0, 10.0, 1.0, 1.0, 0.0};
  std::array<double, kNumControls> R_{0.1, 1.0};
  std::array<double, kNumStates> Qf_{20.0, 20.0, 2.0, 1.0, 0.0};

  State x0_{};
  std::vector<State> x_ref_;
  std::vector<State> x_init_;
  std::vector<Control> u_init_;

  std::vector<State> solution_x_;
  std::vector<Control> solution_u_;
  bool solve_succeeded_ = false;
};

}  // namespace kinematic_ackermann_mpc
