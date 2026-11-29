#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

#include <pinocchio/multibody/model.hpp>

namespace fr3_contact_controller::detail
{
using Joints = std::array<double, 7>;

inline constexpr std::size_t joint2 = 1;
inline constexpr std::size_t joint4 = 3;
inline constexpr Joints hold_kp{600, 120, 600, 120, 250, 150, 50};
inline constexpr Joints hold_kd{50, 12, 50, 12, 30, 25, 15};
inline constexpr Joints effort_limit{12, 12, 12, 12, 5, 5, 5};
inline constexpr double tare_duration = 0.25;
inline constexpr double tare_timeout = 2.0;
inline constexpr double stationary_speed = 0.02;
inline constexpr double pose_tolerance = 0.02;
inline constexpr double transition_duration = 0.15;
inline constexpr double no_contact_travel = 0.01;
inline constexpr double max_tool_travel = 0.02;

enum class Phase {
  taring = 0, seeking_contact, force_control, complete, invalid_state, force_limit,
  workspace_limit, joint_limit, jacobian_limit, no_contact, contact_lost, speed_limit,
  tare_timeout = 14, x_tracking_limit, x_speed_limit, angle_limit, acceleration_limit, wrench_limit
};

inline bool terminal_phase(Phase phase)
{
  return (phase >= Phase::complete && phase <= Phase::speed_limit) ||
         phase >= Phase::tare_timeout;
}

inline double smooth_step(double fraction)
{
  const double s = std::clamp(fraction, 0.0, 1.0);
  return s * s * (3.0 - 2.0 * s);
}

inline bool active_joint(std::size_t i)
{
  return i == joint2 || i == joint4;
}

template<typename Pose>
pinocchio::SE3 read_transform(const Pose & pose)
{
  if (pose.size() != 7 || !std::all_of(pose.begin(), pose.end(),
    [](double value) {return std::isfinite(value);}))
  {
    throw std::invalid_argument("Expected a finite [x, y, z, qx, qy, qz, qw] transform");
  }
  const Eigen::Quaterniond rotation(pose[6], pose[3], pose[4], pose[5]);
  if (std::abs(rotation.norm() - 1.0) > 1e-3) {
    throw std::invalid_argument("Transform quaternion must have unit norm");
  }
  return {rotation.normalized().toRotationMatrix(), Eigen::Vector3d(pose[0], pose[1], pose[2])};
}

struct RobotTransforms
{
  pinocchio::SE3 flange_to_tool{pinocchio::SE3::Identity()};
  pinocchio::SE3 tool_to_stiffness{pinocchio::SE3::Identity()};
  std::chrono::steady_clock::time_point received{};
};

template<typename Interfaces>
std::size_t find_interface(const Interfaces & interfaces, const std::string & name)
{
  const auto found = std::find_if(interfaces.begin(), interfaces.end(),
    [&name](const auto & interface) {return interface.get_name() == name;});
  if (found == interfaces.end()) {
    throw std::invalid_argument("Missing interface " + name);
  }
  return static_cast<std::size_t>(found - interfaces.begin());
}
}  // namespace fr3_contact_controller::detail
