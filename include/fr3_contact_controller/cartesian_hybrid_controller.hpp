#pragma once

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include <array>
#include <memory>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <franka_msgs/msg/franka_robot_state.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "fr3_contact_controller/detail/cartesian_contact_support.hpp"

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

class CartesianHybridController : public controller_interface::ControllerInterface
{
  using Callback = controller_interface::CallbackReturn;
  using Result = controller_interface::return_type;
  using Configuration = controller_interface::InterfaceConfiguration;
  using State = rclcpp_lifecycle::State;
  using Joints = detail::Joints;
  using Phase = detail::Phase;
  using Telemetry = std_msgs::msg::Float64MultiArray;

public:
  Callback on_init() override;

  Configuration command_interface_configuration() const override;

  Configuration state_interface_configuration() const override;

  Callback on_configure(const State &) override;

  Callback on_activate(const State &) override;

  Callback on_deactivate(const State &) override;

  Result update(const rclcpp::Time &, const rclcpp::Duration & period) override;

private:
  void cache_robot_transforms(const franka_msgs::msg::FrankaRobotState & state);

  bool read_state(Eigen::Vector3d & force);

  bool active_joints_in_bounds() const;

  bool stationary_at(const Joints & pose) const;

  bool write_efforts(const Joints & command);

  Result stop(Phase phase, double dt, double step);

  Result ramp_down(double dt, double step);

  void publish(double dt);

  std::string sensor_;
  std::array<std::string, 7> joints_;
  std::array<std::size_t, 7> positions_{}, velocities_{}, efforts_{};
  std::array<std::size_t, 3> forces_{};
  std::array<int, 7> q_index_{}, v_index_{};
  Joints contact_pose_{}, start_{}, previous_{}, handoff_effort_{};
  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> data_;
  pinocchio::FrameIndex flange_frame_{};
  pinocchio::SE3 flange_to_tool_{pinocchio::SE3::Identity()};
  pinocchio::SE3 tool_to_stiffness_{pinocchio::SE3::Identity()};
  Eigen::VectorXd q_, dq_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian_;
  Eigen::Vector3d tool_position_, origin_;
  HybridContact hybrid_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Telemetry>> telemetry_;
  realtime_tools::RealtimeBuffer<detail::RobotTransforms> robot_transforms_;
  rclcpp::Subscription<franka_msgs::msg::FrankaRobotState>::SharedPtr state_subscription_;
  bool use_robot_transforms_{true};
  bool require_contact_pose_{false};
  bool origin_pending_{false};
  bool contact_confirmed_{false};
  bool compensate_friction_{false};
  Phase phase_{Phase::taring};
  double target_{}, max_measured_force_{}, max_vertical_speed_{};
  double kp_{}, ki_{}, duration_{}, ramp_{}, contact_loss_{};
  double friction_filter_time_{}, filtered_force_x_{};
  Eigen::Vector2d tare_sum_, tare_;
  double tare_time_{};
  double elapsed_{}, phase_elapsed_{}, contact_time_{}, integral_{}, preload_{}, vertical_speed_{};
  double measured_{}, reference_{}, compression_{}, publish_elapsed_{};
};
}  // namespace fr3_contact_controller
