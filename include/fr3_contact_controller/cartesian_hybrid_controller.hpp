#pragma once

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include <array>

namespace fr3_contact_controller
{
using PlanarJacobian = Eigen::Matrix<double, 2, 7>;

enum class HybridMotionStatus {ok, jacobian_limit, tracking_limit, speed_limit, invalid_state};

struct HybridContact
{
  double x_offset{0.01};
  double motion_seconds{40.0};
  double hold_seconds{1.0};
  double kp{400.0};
  double kd{20.0};
  double ki{5.0};
  double max_acceleration{8.0};
  double max_error{0.015};
  double max_speed{0.5};
  double integral_limit{0.025};
  double min_singular_value{0.05};
  double jacobian_filter_time{0.01};
  double joint2_excursion{0.80};
  double joint4_excursion{0.80};

  double reference_x{};
  double reference_velocity{};
  double measured_velocity{};
  double wrench_x{};
  double integral{};
  double next_integral{};

  bool valid() const;
  void reset(double start_x);
  HybridMotionStatus update(
    const pinocchio::Model & model, pinocchio::Data & data,
    const Eigen::VectorXd & q, const Eigen::VectorXd & dq,
    const PlanarJacobian & jacobian, const std::array<int, 2> & active,
    double x, double elapsed, double dt);

private:
  double start_x_{};
  bool have_jacobian_{false};
  PlanarJacobian previous_jacobian_{PlanarJacobian::Zero()};
  PlanarJacobian jacobian_derivative_{PlanarJacobian::Zero()};
};
}  // namespace fr3_contact_controller
