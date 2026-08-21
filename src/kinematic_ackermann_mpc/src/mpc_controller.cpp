#include "kinematic_ackermann_mpc/mpc_controller.hpp"

#include <stdexcept>

namespace kinematic_ackermann_mpc
{

MpcController::MpcController(const VehicleParams & params, int N, double dt)
: N_(N), dt_(dt)
{
  problem_ = new MpcProblem(params, N_, dt_);

  app_ = IpoptApplicationFactory();
  app_->Options()->SetStringValue("jacobian_approximation", "finite-difference-values");
  app_->Options()->SetStringValue("hessian_approximation", "limited-memory");
  app_->Options()->SetIntegerValue("print_level", 0);
  app_->Options()->SetStringValue("sb", "yes");  // suppress IPOPT banner

  const Ipopt::ApplicationReturnStatus init_status = app_->Initialize();
  if (init_status != Ipopt::Solve_Succeeded) {
    throw std::runtime_error("IPOPT Initialize() 실패");
  }
}

MpcResult MpcController::solve(
  const State & x0, const std::vector<State> & x_ref,
  const std::vector<State> & x_init, const std::vector<Control> & u_init)
{
  std::vector<State> init_x = x_init;
  std::vector<Control> init_u = u_init;
  if (init_x.empty()) {
    init_x.assign(N_ + 1, x0);
  }
  if (init_u.empty()) {
    init_u.assign(N_, Control{0.0, 0.0});
  }

  problem_->setProblem(x0, x_ref, init_x, init_u);
  app_->OptimizeTNLP(problem_);

  MpcResult result;
  result.success = problem_->solveSucceeded();
  result.x_pred = problem_->solutionX();
  result.u_pred = problem_->solutionU();
  result.u0 = result.u_pred.empty() ? Control{0.0, 0.0} : result.u_pred.front();
  return result;
}

}  // namespace kinematic_ackermann_mpc
