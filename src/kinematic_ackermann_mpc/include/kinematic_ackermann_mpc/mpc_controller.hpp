// IpoptApplication + MpcProblem(TNLP) 을 감싸 solve() 하나로 노출하는 C++ 래퍼.
#pragma once

#include <vector>

#include "IpIpoptApplication.hpp"
#include "kinematic_ackermann_mpc/kinematic_model.hpp"
#include "kinematic_ackermann_mpc/mpc_problem.hpp"
#include "kinematic_ackermann_mpc/vehicle_params.hpp"

namespace kinematic_ackermann_mpc
{

struct MpcResult
{
  Control u0{};
  std::vector<State> x_pred;
  std::vector<Control> u_pred;
  bool success = false;
};

class MpcController
{
public:
  MpcController(const VehicleParams & params, int N, double dt);

  MpcResult solve(
    const State & x0, const std::vector<State> & x_ref,
    const std::vector<State> & x_init = {}, const std::vector<Control> & u_init = {});

  int horizon() const {return N_;}
  double dt() const {return dt_;}

private:
  int N_;
  double dt_;
  Ipopt::SmartPtr<MpcProblem> problem_;
  Ipopt::SmartPtr<Ipopt::IpoptApplication> app_;
};

}  // namespace kinematic_ackermann_mpc
