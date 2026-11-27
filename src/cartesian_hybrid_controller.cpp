#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include <Eigen/LU>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>

#include "fr3_contact_controller/cartesian_hybrid_controller.hpp"

namespace fr3_contact_controller
{

bool HybridContact::valid() const
{
  for (const double value : {
      motion_seconds, hold_seconds, kp, kd, ki, max_acceleration, max_error,
      max_speed, integral_limit, min_singular_value, jacobian_filter_time,
      joint2_excursion, joint4_excursion})
  {
    if (!std::isfinite(value) || value < 0.0) {
      return false;
    }
  }
  return std::isfinite(x_offset) && std::abs(x_offset) <= 0.30 &&
         motion_seconds > 0.0 && max_acceleration > 0.0 && max_error > 0.0 &&
         max_speed > 0.0 && min_singular_value > 0.0 && joint2_excursion > 0.0 &&
         joint4_excursion > 0.0 && 1.875 * std::abs(x_offset) / motion_seconds <= max_speed;
}

void HybridContact::reset(double start_x)
{
  start_x_ = start_x;
  reference_x = start_x;
  reference_velocity = 0.0;
  measured_velocity = 0.0;
  wrench_x = 0.0;
  integral = 0.0;
  next_integral = 0.0;
  have_jacobian_ = false;
  jacobian_derivative_.setZero();
}

HybridMotionStatus HybridContact::update(
  const pinocchio::Model & model, pinocchio::Data & data,
  const Eigen::VectorXd & q, const Eigen::VectorXd & dq,
  const PlanarJacobian & jacobian, const std::array<int, 2> & active,
  double x, double elapsed, double dt)
{
  Eigen::Matrix2d reduced_jacobian;
  reduced_jacobian.col(0) = jacobian.col(active[0]);
  reduced_jacobian.col(1) = jacobian.col(active[1]);
  if (!jacobian.allFinite() ||
    reduced_jacobian.jacobiSvd().singularValues()[1] < min_singular_value)
  {
    return HybridMotionStatus::jacobian_limit;
  }

  if (have_jacobian_) {
    jacobian_derivative_ +=
      (jacobian - previous_jacobian_ - dt * jacobian_derivative_) / (jacobian_filter_time + dt);
  }
  previous_jacobian_ = jacobian;
  have_jacobian_ = true;

  const double s = std::clamp(elapsed / motion_seconds, 0.0, 1.0);
  reference_x = start_x_ + x_offset * s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
  reference_velocity = x_offset * 30.0 * s * s * (1.0 - s) * (1.0 - s) / motion_seconds;
  const double reference_acceleration =
    x_offset * 60.0 * s * (1.0 - s) * (1.0 - 2.0 * s) / (motion_seconds * motion_seconds);
  measured_velocity = jacobian.row(0).dot(dq);
  const double position_error = reference_x - x;
  if (!std::isfinite(measured_velocity) || !std::isfinite(reference_acceleration)) {
    return HybridMotionStatus::invalid_state;
  }
  if (std::abs(position_error) > max_error) {
    return HybridMotionStatus::tracking_limit;
  }
  if (std::abs(measured_velocity) > max_speed) {
    return HybridMotionStatus::speed_limit;
  }

  const double pd =
    reference_acceleration + kp * position_error + kd * (reference_velocity - measured_velocity);
  next_integral = integral;
  if (elapsed >= motion_seconds) {
    const double trial = std::clamp(integral + ki * dt * position_error, -integral_limit, integral_limit);
    if (!((pd + trial > max_acceleration && trial > integral) ||
      (pd + trial < -max_acceleration && trial < integral)))
    {
      next_integral = trial;
    }
  }
  const double acceleration = std::clamp(pd + next_integral, -max_acceleration, max_acceleration);

  const Eigen::Ref<const Eigen::VectorXd> configuration(q);
  const Eigen::Ref<const Eigen::VectorXd> velocity(dq);
  const auto & full_mass = pinocchio::crba(model, data, configuration);
  Eigen::Matrix2d mass;
  for (std::size_t i = 0; i < active.size(); ++i) {
    for (std::size_t j = 0; j < active.size(); ++j) {
      // CRBA fills the upper triangle.
      mass(i, j) = full_mass(std::min(active[i], active[j]), std::max(active[i], active[j]));
    }
  }
  // The controller sets model gravity to zero. Franka compensates gravity in effort mode.
  const auto & nonlinear = pinocchio::nonLinearEffects(model, data, configuration, velocity);
  const Eigen::Vector2d coriolis(nonlinear[active[0]], nonlinear[active[1]]);
  const Eigen::Matrix2d inverse = reduced_jacobian.inverse();
  const Eigen::Matrix2d inertia = inverse.transpose() * mass * inverse;
  const Eigen::Vector2d bias = inverse.transpose() * coriolis - inertia * (jacobian_derivative_ * dq);
  wrench_x = inertia(0, 0) * acceleration + bias.x();
  return std::isfinite(pd) && std::isfinite(wrench_x) ?
         HybridMotionStatus::ok : HybridMotionStatus::invalid_state;
}

}  // namespace fr3_contact_controller
