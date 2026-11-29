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
enum class Iac1FrictionStatus {ok, jacobian_limit, angle_limit, acceleration_limit, wrench_limit, invalid};

struct Iac1FrictionTracking
{
  double x_offset{0.01};
  double z_offset{0.0};
  double nominal_angle{0.0};
  double initial_angle{0.0};
  double max_angle_offset{0.4363323130};
  double gamma{0.001};
  double kp{25.0};
  double kv{22.0};
  double max_acceleration{6.0};
  double difference_step{0.0001};
  double min_singular_value{0.05};
  double max_x_speed{0.5};
  double max_target_offset{0.10};
  double max_wrench{12.0};
  double trajectory_seconds{40.0};
  double run_seconds{40.0};
  double joint_excursion{0.30};
  double friction_filter_time{0.1};
  bool tangent_motion_only{false};
  bool compensate_friction{false};

  Eigen::Vector2d start{Eigen::Vector2d::Zero()};
  Eigen::Vector2d reference{Eigen::Vector2d::Zero()};
  Eigen::Vector2d reference_velocity{Eigen::Vector2d::Zero()};
  Eigen::Vector2d wrench{Eigen::Vector2d::Zero()};
  double effective_angle{};
  double estimate{};
  double estimate_rate{};
  Eigen::Vector2d friction_force_sample{Eigen::Vector2d::Zero()};
  double friction_feedforward{};

  bool valid(double max_z_speed, double max_tool_travel) const;
  void prepare(int nq, int nv);
  void reset(const Eigen::Vector2d & position);
  Eigen::Vector2d nominal_normal() const;
  bool usable(const Eigen::Matrix2d & jacobian) const;
  Iac1FrictionStatus update(
    const pinocchio::Model & model, pinocchio::Data & data,
    const Eigen::VectorXd & q, const Eigen::Vector2d & active_velocity,
    const Eigen::Matrix2d & jacobian, const std::array<int, 2> & active_q,
    const std::array<int, 2> & active_v, pinocchio::FrameIndex flange_frame,
    const pinocchio::SE3 & flange_to_tool, const Eigen::Vector2d & position,
    double measured, double compression, double elapsed, bool first_contact,
    const Eigen::Vector2d & force, double dt);

private:
  double filtered_force_x_{};
  Eigen::VectorXd sample_q_, reduced_velocity_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> sample_jacobian_;
};

class CartesianHybridIac1FrictionController : public controller_interface::ControllerInterface
{
  using Callback = controller_interface::CallbackReturn;
  using Result = controller_interface::return_type;
  using Configuration = controller_interface::InterfaceConfiguration;
  using State = rclcpp_lifecycle::State;
  using Joints = detail::Joints;
  using Phase = detail::Phase;
  using PlanarJacobian = Eigen::Matrix<double, 2, 7>;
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
  Phase update_iac1(
    const Eigen::Vector2d & position, const Eigen::Vector2d & force,
    const Eigen::Matrix2d & jacobian, const std::array<int, 2> & active_v, double dt);

  bool read_analytic_force(Eigen::Vector2d & force) const;

  void cache_robot_transforms(const franka_msgs::msg::FrankaRobotState & state);

  bool read_state(Eigen::Vector3d & force);

  bool update_force_feedback(const Eigen::Vector2d & tared_force);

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
  Iac1FrictionTracking iac1_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Telemetry>> telemetry_;
  realtime_tools::RealtimeBuffer<detail::RobotTransforms> robot_transforms_;
  rclcpp::Subscription<franka_msgs::msg::FrankaRobotState>::SharedPtr state_subscription_;
  bool use_robot_transforms_{true};
  bool require_contact_pose_{false};
  bool origin_pending_{false};
  bool contact_confirmed_{false};
  Phase phase_{Phase::taring};
  double target_{}, max_measured_force_{}, max_vertical_speed_{};
  double kp_{}, duration_{}, ramp_{}, contact_loss_{};
  double force_ki_{}, force_integral_{};
  Eigen::Vector2d tare_sum_, tare_;
  double tare_time_{}, contact_start_{}, horizontal_speed_{};
  double elapsed_{}, phase_elapsed_{}, contact_time_{}, preload_{}, vertical_speed_{};
  double measured_{}, reference_{}, compression_{}, publish_elapsed_{};

  bool use_analytic_force_{false};
  bool use_normal_force_feedback_{false};
  std::array<std::size_t, 2> analytic_force_indices_{};
};
}  // namespace fr3_contact_controller
