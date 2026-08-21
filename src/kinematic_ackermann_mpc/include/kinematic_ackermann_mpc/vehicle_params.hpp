// 차량 재원 로딩.
//
// docs/차량 재원 값.txt 가 유일한 SoT 이며, 그 파일의 주석대로 이 노드도 자체 yaml 로
// 값을 복제하지 않고 launch 시 --params-file 로 그 파일을 그대로 로드해서 쓴다
// (예: launch/mpc_demo.launch.py 참조).
//
// 원본 파일에 없는 값(가속도/감속도, 조향각속도 한계)은 이 패키지 전용 파라미터
// (mpc_placeholder_*) 로 별도 선언한 임시값을 사용한다. 실측값이 확보되면
// launch 파라미터만 덮어쓰면 되고, 코드 수정은 필요 없다.
#pragma once

#include <array>
#include <cmath>
#include <vector>

#include "kinematic_ackermann_mpc/kinematic_model.hpp"
#include "rclcpp/rclcpp.hpp"

namespace kinematic_ackermann_mpc
{

// ── PLACEHOLDER 값 (원본 SoT 파일에 없음 — TODO: 실측/사양값으로 교체) ─────────
// 참고: issue/001_차량_재원_값_MPC_충분성_검토.md
constexpr double kPlaceholderAccelerationMaxMps2 = 0.3;  // TODO
constexpr double kPlaceholderDecelerationMaxMps2 = 0.5;  // TODO
constexpr double kPlaceholderSteeringRateMaxDegPs = 15.0;  // TODO

struct AxleSteerLimit
{
  double max_deg;
  double min_deg;
};

struct VehicleParams
{
  // 1,4축 대칭 / 2,3축 대칭 (l3 = -l2, l4 = -l1 은 원본에 없는 대칭 가정 —
  // issue/001 제안 조치 참조, 사용자가 확인한 사항).
  double l1 = 0.0;
  double l2 = 0.0;
  double l3 = 0.0;
  double l4 = 0.0;

  double track_width = 0.0;
  double min_turn_radius = 0.0;

  // 축별 대표 조향각 한계 (deg). 좌/우 중 더 보수적인 쪽을 대표값으로 쓰는 단순화 —
  // TODO: 축별 2-휠 모델로 확장 시 좌/우 분리 필요.
  std::array<AxleSteerLimit, kNumAxles> axle_steer_limits{};

  double v_max = 0.0;
  double v_min = 0.0;  // 최소 제어가능(creep) 속도 — 정지(v=0)와는 별개. mpc_problem.cpp 참조.

  double acceleration_max = kPlaceholderAccelerationMaxMps2;
  double deceleration_max = kPlaceholderDecelerationMaxMps2;
  double steering_rate_max_deg = kPlaceholderSteeringRateMaxDegPs;

  std::array<double, kNumAxles> axleOffsets() const {return {l1, l2, l3, l4};}
  double kappaMax() const {return 1.0 / min_turn_radius;}
  double steeringRateMaxRad() const {return steering_rate_max_deg * M_PI / 180.0;}

  // node 에 vehicle_* 파라미터를 declare 하고 현재 값(launch --params-file 로 주입된
  // 값 포함)을 읽어 VehicleParams 를 구성한다.
  static VehicleParams declareAndLoad(rclcpp::Node & node)
  {
    VehicleParams p;

    p.l1 = node.declare_parameter<double>("vehicle_wheelbase_l1", 4.65);
    p.l2 = node.declare_parameter<double>("vehicle_wheelbase_l2", 3.0);
    p.l3 = -p.l2;
    p.l4 = -p.l1;

    p.track_width = node.declare_parameter<double>("vehicle_track_width", 2.533);
    p.min_turn_radius = node.declare_parameter<double>("vehicle_min_turn_radius", 8.5);

    const std::vector<double> default_wheel_deg{
      33.0, -27.4, 27.4, -33.0,
      30.0, -23.0, 23.0, -30.0,
      30.0, -23.0, 23.0, -30.0,
      33.0, -27.4, 27.4, -33.0};
    const auto wheel_deg = node.declare_parameter<std::vector<double>>(
      "vehicle_per_wheel_steering_limits_deg", default_wheel_deg);

    for (int i = 0; i < kNumAxles; ++i) {
      const double l_max = wheel_deg[4 * i + 0];
      const double l_min = wheel_deg[4 * i + 1];
      const double r_max = wheel_deg[4 * i + 2];
      const double r_min = wheel_deg[4 * i + 3];
      p.axle_steer_limits[i] = AxleSteerLimit{std::min(l_max, r_max), std::max(l_min, r_min)};
    }

    p.v_max = node.declare_parameter<double>("vehicle_max_speed", 8.3);
    p.v_min = node.declare_parameter<double>("vehicle_min_speed", 0.5);

    const double accel = node.declare_parameter<double>("vehicle_acceleration_max", 0.0);
    const double decel = node.declare_parameter<double>("vehicle_deceleration_max", 0.0);

    p.acceleration_max = node.declare_parameter<double>(
      "mpc_placeholder_acceleration_max_mps2",
      accel > 0.0 ? accel : kPlaceholderAccelerationMaxMps2);
    p.deceleration_max = node.declare_parameter<double>(
      "mpc_placeholder_deceleration_max_mps2",
      decel > 0.0 ? decel : kPlaceholderDecelerationMaxMps2);
    p.steering_rate_max_deg = node.declare_parameter<double>(
      "mpc_placeholder_steering_rate_max_degps", kPlaceholderSteeringRateMaxDegPs);

    return p;
  }
};

}  // namespace kinematic_ackermann_mpc
