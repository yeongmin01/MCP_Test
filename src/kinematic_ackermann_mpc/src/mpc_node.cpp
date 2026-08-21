// 완만한 좌회전 참조궤적을 반복 solve 하는 기본 뼈대 노드.
//
// TODO: 실제 통합 시 아래를 실차 인터페이스로 교체
//   - x0: /odom(nav_msgs/Odometry) 등 상태추정 결과로 대체 (현재는 이전 solve 의
//     예측값으로 워ーム스타트만 하고, x0 자체는 데모 궤적을 그대로 적분해서 사용)
//   - x_ref: 상위 플래너의 참조궤적(nav_msgs/Path 등)으로 대체
//   - 출력: 축별 조향각/구동 명령의 실제 액추에이터 인터페이스가 아직 정의되어
//     있지 않아(준비사항 문서 §4,§5), 우선 로그 + Float64MultiArray 로만 발행한다.
#include <chrono>
#include <cmath>
#include <memory>

#include "kinematic_ackermann_mpc/kinematic_model.hpp"
#include "kinematic_ackermann_mpc/mpc_controller.hpp"
#include "kinematic_ackermann_mpc/vehicle_params.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

using namespace std::chrono_literals;

namespace kinematic_ackermann_mpc
{

class MpcNode : public rclcpp::Node
{
public:
  MpcNode()
  : Node("kinematic_ackermann_mpc_node")
  {
    const auto params = VehicleParams::declareAndLoad(*this);
    const int N = this->declare_parameter<int>("mpc_horizon_steps", 20);
    const double dt = this->declare_parameter<double>("mpc_dt", 0.1);
    const double v_ref = this->declare_parameter<double>("demo_v_ref", 2.0);
    const double kappa_ref = this->declare_parameter<double>("demo_kappa_ref", 0.05);

    RCLCPP_INFO(get_logger(), "axle offsets (m): %.3f %.3f %.3f %.3f",
      params.l1, params.l2, params.l3, params.l4);
    RCLCPP_INFO(get_logger(), "kappa_max (1/m): %.4f", params.kappaMax());
    RCLCPP_INFO(
      get_logger(), "accel_max/decel_max (m/s^2, PLACEHOLDER): %.2f / %.2f",
      params.acceleration_max, params.deceleration_max);
    RCLCPP_INFO(
      get_logger(), "steering_rate_max (deg/s, PLACEHOLDER): %.1f",
      params.steering_rate_max_deg);

    controller_ = std::make_unique<MpcController>(params, N, dt);
    v_ref_ = v_ref;
    kappa_ref_ = kappa_ref;
    state_ = State{0.0, 0.0, 0.0, v_ref, kappa_ref};

    cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("mpc/cmd", 10);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(dt), std::bind(&MpcNode::onTimer, this));
  }

private:
  void onTimer()
  {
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

    const auto result = controller_->solve(state_, x_ref);

    std_msgs::msg::Float64MultiArray msg;
    msg.data = {result.u0[0], result.u0[1]};
    cmd_pub_->publish(msg);

    RCLCPP_INFO(
      get_logger(), "solve success=%d  u0=[a=%.3f, kappa_dot=%.3f]  state=[x=%.2f y=%.2f psi=%.2f v=%.2f kappa=%.3f]",
      result.success, result.u0[0], result.u0[1], state_[0], state_[1], state_[2], state_[3],
      state_[4]);

    // TODO: 실제 odometry 로 교체. 지금은 예측 궤적 1스텝으로 상태를 전진시켜
    // 데모/스모크 테스트 목적으로만 폐루프처럼 흉내낸다.
    if (result.success && result.x_pred.size() > 1) {
      state_ = result.x_pred[1];
    }
  }

  std::unique_ptr<MpcController> controller_;
  State state_{};
  double v_ref_ = 0.0;
  double kappa_ref_ = 0.0;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace kinematic_ackermann_mpc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<kinematic_ackermann_mpc::MpcNode>());
  rclcpp::shutdown();
  return 0;
}
