#include "fr3_contact_controller/cartesian_hybrid_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/LU>
#include <Eigen/SVD>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/qos.hpp>

namespace fr3_contact_controller
{
namespace
{
constexpr std::pair<const char *, double HybridContact::*> hybrid_parameters[]{
  {"x_offset_m", &HybridContact::x_offset},
  {"x_motion_s", &HybridContact::motion_seconds},
  {"x_final_hold_s", &HybridContact::hold_seconds},
  {"x_kp", &HybridContact::kp},
  {"x_kd", &HybridContact::kd},
  {"x_ki", &HybridContact::ki},
  {"x_max_acceleration", &HybridContact::max_acceleration},
  {"x_max_error_m", &HybridContact::max_error},
  {"x_max_speed_m_s", &HybridContact::max_speed},
  {"x_integral_limit_m_s2", &HybridContact::integral_limit},
  {"min_xz_singular_value_m_rad", &HybridContact::min_singular_value},
  {"jacobian_filter_time_s", &HybridContact::jacobian_filter_time},
  {"active_excursion_rad", &HybridContact::joint2_excursion},
  {"joint_4_excursion_rad", &HybridContact::joint4_excursion},
};
}  // namespace

using detail::RobotTransforms;
using detail::active_joint;
using detail::effort_limit;
using detail::find_interface;
using detail::hold_kd;
using detail::hold_kp;
using detail::joint2;
using detail::joint4;
using detail::max_tool_travel;
using detail::no_contact_travel;
using detail::pose_tolerance;
using detail::read_transform;
using detail::smooth_step;
using detail::stationary_speed;
using detail::tare_duration;
using detail::tare_timeout;
using detail::terminal_phase;
using detail::transition_duration;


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

CartesianHybridController::Callback CartesianHybridController::on_init()
{
  auto_declare<std::string>("force_sensor", "fr3_tcp");
  auto_declare<std::string>("flange_frame", "fr3_link8");
  auto_declare<std::string>("robot_state_topic", "/franka_robot_state_broadcaster/robot_state");
  auto_declare<std::vector<double>>("flange_to_tool", {});
  auto_declare<std::vector<double>>("tool_to_stiffness", {});
  auto_declare<bool>("require_contact_pose", false);
  auto_declare<std::vector<double>>(
    "contact_pose", {-0.0675195, 0.396815, 0.0480358, -1.59451, -0.0303511, 2.00252, 0.828859});
  auto_declare<double>("force_target", 2.0);
  auto_declare<double>("max_measured_force", 12.0);
  auto_declare<double>("max_vertical_speed", 0.02);
  auto_declare<double>("force_kp", 0.2);
  auto_declare<double>("force_ki", 0.5);
  auto_declare<bool>("friction_compensation_enabled", false);
  auto_declare<double>("friction_compensation_filter_time_s", 0.1);
  for (const auto & [name, field] : hybrid_parameters) {
    auto_declare<double>(name, hybrid_.*field);
  }
  auto_declare<double>("force_ramp", 2.0);
  auto_declare<double>("contact_loss", 0.5);
  return Callback::SUCCESS;
}

auto CartesianHybridController::command_interface_configuration() const -> Configuration
{
  Configuration config{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joints_) {
    config.names.push_back(joint + "/effort");
  }
  return config;
}

auto CartesianHybridController::state_interface_configuration() const -> Configuration
{
  Configuration config{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joints_) {
    config.names.push_back(joint + "/position");
    config.names.push_back(joint + "/velocity");
  }
  for (const auto * axis : {"/force.x", "/force.y", "/force.z"}) {
    config.names.push_back(sensor_ + axis);
  }
  return config;
}

CartesianHybridController::Callback CartesianHybridController::on_configure(const State &)
{
  const auto node = get_node();
  try {
    sensor_ = node->get_parameter("force_sensor").as_string();
    const auto flange = node->get_parameter("flange_frame").as_string();
    const auto flange_to_tool = node->get_parameter("flange_to_tool").as_double_array();
    const auto tool_to_stiffness = node->get_parameter("tool_to_stiffness").as_double_array();
    if (flange_to_tool.empty() != tool_to_stiffness.empty()) {
      throw std::invalid_argument("Set both tool transforms or leave both unset");
    }
    use_robot_transforms_ = flange_to_tool.empty();
    if (!use_robot_transforms_) {
      flange_to_tool_ = read_transform(flange_to_tool);
      tool_to_stiffness_ = read_transform(tool_to_stiffness);
    }
    const auto pose = node->get_parameter("contact_pose").as_double_array();
    require_contact_pose_ = node->get_parameter("require_contact_pose").as_bool();
    target_ = node->get_parameter("force_target").as_double();
    max_measured_force_ = node->get_parameter("max_measured_force").as_double();
    max_vertical_speed_ = node->get_parameter("max_vertical_speed").as_double();
    kp_ = node->get_parameter("force_kp").as_double();
    ramp_ = node->get_parameter("force_ramp").as_double();
    contact_loss_ = node->get_parameter("contact_loss").as_double();
    ki_ = node->get_parameter("force_ki").as_double();
    compensate_friction_ = node->get_parameter("friction_compensation_enabled").as_bool();
    friction_filter_time_ = node->get_parameter("friction_compensation_filter_time_s").as_double();
    if (!std::isfinite(friction_filter_time_) || friction_filter_time_ < 0.0) {
      throw std::invalid_argument("friction_compensation_filter_time_s must be finite and nonnegative");
    }
    for (const auto & [name, field] : hybrid_parameters) {
      hybrid_.*field = node->get_parameter(name).as_double();
    }
    if (!hybrid_.valid()) {
      throw std::invalid_argument("Invalid hybrid x trajectory, gains, or limits");
    }
    duration_ = hybrid_.motion_seconds + hybrid_.hold_seconds + ramp_;
    for (const double value : {target_, kp_, ki_, duration_, ramp_, contact_loss_}) {
      if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument("Force and timing parameters must be finite and nonnegative");
      }
    }
    if (sensor_.empty() || pose.size() != joints_.size() || target_ < 0.5 || target_ > 10.0 ||
      ramp_ <= 0.0 || duration_ < 2.0 * ramp_ || contact_loss_ > target_)
    {
      throw std::invalid_argument("Invalid force target, ramp, contact threshold, sensor, or pose");
    }
    if (!std::isfinite(max_vertical_speed_) || max_vertical_speed_ <= 0.0) {
      throw std::invalid_argument("max_vertical_speed must be finite and positive");
    }
    if (!std::isfinite(max_measured_force_) || max_measured_force_ <= 0.0) {
      throw std::invalid_argument("max_measured_force must be finite and positive");
    }

    model_ = pinocchio::Model{};
    pinocchio::urdf::buildModelFromXML(get_robot_description(), model_);
    model_.gravity.setZero();
    if (model_.nq != 7 || model_.nv != 7 || !model_.existFrame(flange)) {
      throw std::invalid_argument("Expected a seven-joint FR3 model containing the flange frame");
    }
    flange_frame_ = model_.getFrameId(flange);
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      joints_[i] = "fr3_joint" + std::to_string(i + 1);
      if (!model_.existJointName(joints_[i])) {
        throw std::invalid_argument("Missing model joint " + joints_[i]);
      }
      const auto & joint = model_.joints[model_.getJointId(joints_[i])];
      if (joint.nq() != 1 || joint.nv() != 1 || !std::isfinite(pose[i])) {
        throw std::invalid_argument("Invalid contact pose or model joint " + joints_[i]);
      }
      q_index_[i] = joint.idx_q();
      v_index_[i] = joint.idx_v();
      if (pose[i] < model_.lowerPositionLimit[q_index_[i]] ||
        pose[i] > model_.upperPositionLimit[q_index_[i]])
      {
        throw std::invalid_argument("Contact pose outside model limits for " + joints_[i]);
      }
      contact_pose_[i] = pose[i];
    }
    data_ = std::make_unique<pinocchio::Data>(model_);
    q_.setZero(model_.nq);
    dq_.setZero(model_.nv);
    jacobian_.setZero(6, model_.nv);
    auto publisher = rclcpp::create_publisher<Telemetry>(
      *node, "~/force_tracking", rclcpp::QoS(10));
    telemetry_ = std::make_unique<realtime_tools::RealtimePublisher<Telemetry>>(publisher);
    telemetry_->lock();
    telemetry_->msg_.data.resize(21);
    telemetry_->unlock();
    state_subscription_.reset();
    robot_transforms_.writeFromNonRT(RobotTransforms{});
    if (use_robot_transforms_) {
      const auto topic = node->get_parameter("robot_state_topic").as_string();
      state_subscription_ = node->create_subscription<franka_msgs::msg::FrankaRobotState>(
        topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](const franka_msgs::msg::FrankaRobotState & state) {
          cache_robot_transforms(state);
        });
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "Cannot configure Cartesian hybrid controller: %s", error.what());
    return Callback::ERROR;
  }
  return Callback::SUCCESS;
}

CartesianHybridController::Callback CartesianHybridController::on_activate(const State &)
{
  if (use_robot_transforms_) {
    const auto & transforms = *robot_transforms_.readFromRT();
    if (std::chrono::steady_clock::now() - transforms.received > std::chrono::seconds(1)) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "No recent valid tool transforms on robot_state_topic. Check the Franka state broadcaster");
      return Callback::ERROR;
    }
    flange_to_tool_ = transforms.flange_to_tool;
    tool_to_stiffness_ = transforms.tool_to_stiffness;
  }
  try {
    const auto command_names = command_interface_configuration().names;
    const auto state_names = state_interface_configuration().names;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      efforts_[i] = find_interface(command_interfaces_, command_names[i]);
      positions_[i] = find_interface(state_interfaces_, state_names[2 * i]);
      velocities_[i] = find_interface(state_interfaces_, state_names[2 * i + 1]);
    }
    for (std::size_t i = 0; i < forces_.size(); ++i) {
      forces_[i] = find_interface(state_interfaces_, state_names[2 * joints_.size() + i]);
    }
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
    return Callback::ERROR;
  }
  Eigen::Vector3d force;
  if (!read_state(force)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Could not read valid joint and force states");
    return Callback::ERROR;
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    start_[i] = q_[q_index_[i]];
  }
  if (!stationary_at(require_contact_pose_ ? contact_pose_ : start_)) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Start stationary within joint limits and, if required, within 0.02 rad of contact_pose");
    return Callback::ERROR;
  }

  previous_.fill(0.0);
  tare_sum_.setZero();
  tare_.setZero();
  tare_time_ = 0.0;
  elapsed_ = 0.0;
  phase_elapsed_ = 0.0;
  contact_time_ = 0.0;
  contact_confirmed_ = false;
  integral_ = 0.0;
  filtered_force_x_ = 0.0;
  preload_ = 0.0;
  tool_position_.setZero();
  origin_.setZero();
  measured_ = 0.0;
  reference_ = 0.0;
  compression_ = 0.0;
  vertical_speed_ = 0.0;
  publish_elapsed_ = 0.0;
  phase_ = Phase::taring;
  origin_pending_ = true;
  hybrid_.reset(0.0);
  return write_efforts(previous_) ? Callback::SUCCESS : Callback::ERROR;
}

CartesianHybridController::Callback CartesianHybridController::on_deactivate(const State &)
{
  previous_.fill(0.0);
  return write_efforts(previous_) ? Callback::SUCCESS : Callback::ERROR;
}

auto CartesianHybridController::update(
  const rclcpp::Time &, const rclcpp::Duration & period) -> Result
{
  const double dt = period.seconds();
  if (dt <= 0.0) {
    return Result::OK;
  }
  const double step = 100.0 * std::min(dt, 0.001);
  if (terminal_phase(phase_)) {
    return ramp_down(dt, step);
  }
  Eigen::Vector3d sensor_force;
  if (dt > 0.02 || !read_state(sensor_force)) {
    return stop(Phase::invalid_state, dt, step);
  }

  jacobian_.setZero();
  pinocchio::computeJointJacobians(model_, *data_, q_);
  pinocchio::updateFramePlacement(model_, *data_, flange_frame_);
  pinocchio::getFrameJacobian(
    model_, *data_, flange_frame_, pinocchio::LOCAL_WORLD_ALIGNED, jacobian_);
  const auto & flange = data_->oMf[flange_frame_];
  const auto tool = flange * flange_to_tool_;
  tool_position_ = tool.translation();
  const Eigen::Vector3d force = -(tool.rotation() * tool_to_stiffness_.rotation()) * sensor_force;
  if (!tool_position_.allFinite() || !force.allFinite() || !jacobian_.allFinite()) {
    return stop(Phase::invalid_state, dt, step);
  }
  elapsed_ += dt;
  const Eigen::Vector2d planar_force(force.x(), force.z());
  Eigen::Vector2d tared_force = planar_force - tare_;
  measured_ = tared_force.y();
  if (!std::isfinite(measured_) || std::abs(measured_) > max_measured_force_) {
    return stop(Phase::force_limit, dt, step);
  }

  // Shift the flange Jacobian to the tool point without changing the world-aligned axes.
  const Eigen::Vector3d offset = tool_position_ - flange.translation();
  Eigen::Matrix<double, 1, 7> z_jacobian;
  PlanarJacobian planar_jacobian;
  for (Eigen::Index i = 0; i < z_jacobian.size(); ++i) {
    const Eigen::Vector3d tool_shift = jacobian_.col(i).tail<3>().cross(offset);
    z_jacobian[i] = jacobian_(2, i) + tool_shift.z();
    planar_jacobian(0, i) = jacobian_(0, i) + tool_shift.x();
  }
  if (!z_jacobian.allFinite() ||
    std::hypot(z_jacobian[v_index_[joint2]], z_jacobian[v_index_[joint4]]) < 0.05)
  {
    return stop(Phase::jacobian_limit, dt, step);
  }
  vertical_speed_ = (z_jacobian * dq_).value();
  if (!std::isfinite(vertical_speed_) || std::abs(vertical_speed_) > max_vertical_speed_) {
    return stop(Phase::speed_limit, dt, step);
  }
  const std::array<int, 2> active_v{v_index_[joint2], v_index_[joint4]};

  if (origin_pending_) {
    origin_ = tool_position_;
    origin_pending_ = false;
    hybrid_.reference_x = origin_.x();
  }
  const Eigen::Vector3d displacement = tool_position_ - origin_;
  bool outside_workspace = std::hypot(displacement.x(), displacement.z()) > max_tool_travel;
  if (phase_ == Phase::force_control) {
    outside_workspace = std::abs(displacement.z()) > max_tool_travel ||
      displacement.x() < std::min(0.0, hybrid_.x_offset) - hybrid_.max_error ||
      displacement.x() > std::max(0.0, hybrid_.x_offset) + hybrid_.max_error;
  }
  if (outside_workspace) {
    return stop(Phase::workspace_limit, dt, step);
  }
  if (!active_joints_in_bounds()) {
    return stop(Phase::joint_limit, dt, step);
  }

  phase_elapsed_ += dt;
  if (phase_ == Phase::taring) {
    if (stationary_at(start_)) {
      tare_sum_ += planar_force * dt;
      tare_time_ += dt;
    } else {
      tare_sum_.setZero();
      tare_time_ = 0.0;
    }
    if (tare_time_ >= tare_duration) {
      tare_ = tare_sum_ / tare_time_;
      tared_force = planar_force - tare_;
      measured_ = tared_force.y();
      if (std::abs(measured_) > max_measured_force_) {
        return stop(Phase::force_limit, dt, step);
      }
      phase_ = Phase::force_control;
      phase_elapsed_ = 0.0;
      const double preload_signal = measured_;
      preload_ = std::clamp(preload_signal, 0.0, 10.0);
      handoff_effort_ = previous_;
      origin_.x() = tool_position_.x();
      hybrid_.reset(origin_.x());
    } else if (phase_elapsed_ >= tare_timeout) {
      return stop(Phase::tare_timeout, dt, step);
    }
  }

  reference_ = 0.0;
  double raw_force = 0.0;
  if (phase_ == Phase::force_control) {
    if (!contact_confirmed_) {
      if (phase_elapsed_ >= 4.0 || std::abs(displacement.z()) >= no_contact_travel) {
        return stop(Phase::no_contact, dt, step);
      }
      if (phase_elapsed_ > 0.0) {
        contact_time_ = measured_ >= std::max(0.5, contact_loss_) ? contact_time_ + dt : 0.0;
        contact_confirmed_ = contact_time_ >= 0.03;
      }
    }
    const double unload_start = hybrid_.motion_seconds + hybrid_.hold_seconds;
    const bool unloading = phase_elapsed_ >= unload_start;
    const bool contact_lost = contact_confirmed_ && measured_ < contact_loss_;
    if (phase_elapsed_ >= duration_ || (unloading && contact_lost)) {
      return stop(Phase::complete, dt, step);
    }
    if (contact_lost) {
      return stop(Phase::contact_lost, dt, step);
    }
    const double unload_force = preload_;
    reference_ = unloading ? unload_force +
      (target_ - unload_force) * smooth_step((duration_ - phase_elapsed_) / ramp_) :
      preload_ + smooth_step(phase_elapsed_ / ramp_) * (target_ - preload_);
    raw_force = reference_ + kp_ * (reference_ - measured_) + integral_;
    compression_ = std::clamp(raw_force, 0.0, 10.0);
  } else {
    compression_ = 0.0;
  }
  if (!std::isfinite(raw_force)) {
    return stop(Phase::invalid_state, dt, step);
  }

  if (phase_ == Phase::force_control) {
    planar_jacobian.row(1) = z_jacobian;
    const auto status = hybrid_.update(
      model_, *data_, q_, dq_, planar_jacobian, active_v,
      tool_position_.x(), phase_elapsed_, dt);
    switch (status) {
      case HybridMotionStatus::ok:
        break;
      case HybridMotionStatus::jacobian_limit:
        return stop(Phase::jacobian_limit, dt, step);
      case HybridMotionStatus::tracking_limit:
        return stop(Phase::x_tracking_limit, dt, step);
      case HybridMotionStatus::speed_limit:
        return stop(Phase::x_speed_limit, dt, step);
      case HybridMotionStatus::invalid_state:
        return stop(Phase::invalid_state, dt, step);
    }
    if (compensate_friction_ && contact_confirmed_ && hybrid_.x_offset > 0.0) {
      if (tared_force.norm() > max_measured_force_) {
        return stop(Phase::force_limit, dt, step);
      }
      if (friction_filter_time_ > 0.0) {
        const double alpha = -std::expm1(-dt / friction_filter_time_);
        filtered_force_x_ += alpha * (tared_force.x() - filtered_force_x_);
      } else {
        filtered_force_x_ = tared_force.x();
      }
      // The measured load is environment-on-tool. Oppose negative X drag.
      hybrid_.wrench_x += std::max(0.0, -filtered_force_x_);
    }
  }

  const double blend = smooth_step(phase_elapsed_ / transition_duration);
  Joints command{};
  bool active_limited = false;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const double position_error = start_[i] - q_[q_index_[i]];
    const bool active = active_joint(i);
    const double excursion = active && phase_ == Phase::force_control ?
      (i == joint2 ? hybrid_.joint2_excursion : hybrid_.joint4_excursion) :
      (active ? 0.10 : 0.08);
    if (std::abs(position_error) > excursion) {
      return stop(Phase::joint_limit, dt, step);
    }
    const double velocity = dq_[v_index_[i]];
    double raw = hold_kp[i] * position_error - hold_kd[i] * velocity;
    if (active && phase_ == Phase::force_control) {
      const auto index = v_index_[i];
      const double force_effort =
        -compression_ * z_jacobian[index] + hybrid_.wrench_x * planar_jacobian(0, index);
      raw = handoff_effort_[i] + blend * (force_effort - handoff_effort_[i]);
    }
    if (!std::isfinite(raw)) {
      return stop(Phase::invalid_state, dt, step);
    }
    const double bounded = std::clamp(raw, -effort_limit[i], effort_limit[i]);
    command[i] = std::clamp(bounded, previous_[i] - step, previous_[i] + step);
    active_limited |= active && command[i] != raw;
  }

  const double error = reference_ - measured_;
  const bool can_integrate = (raw_force > 0.0 && raw_force < 10.0) ||
    (raw_force >= 10.0 && error < 0.0) || (raw_force <= 0.0 && error > 0.0);
  if (phase_ == Phase::force_control && contact_confirmed_ &&
    blend >= 1.0 && !active_limited && can_integrate)
  {
    integral_ = std::clamp(integral_ + ki_ * dt * error, -2.0, 2.0);
  }
  if (phase_ == Phase::force_control && blend >= 1.0 && !active_limited) {
    hybrid_.integral = hybrid_.next_integral;
  }
  if (!write_efforts(command)) {
    write_efforts(Joints{});
    return Result::ERROR;
  }
  previous_ = command;
  publish(dt);
  return Result::OK;
}

void CartesianHybridController::cache_robot_transforms(
  const franka_msgs::msg::FrankaRobotState & state)
{
  const auto as_transform = [](const auto & pose) {
    const auto & p = pose.position;
    const auto & q = pose.orientation;
    return read_transform(std::array<double, 7>{p.x, p.y, p.z, q.x, q.y, q.z, q.w});
  };
  RobotTransforms transforms;
  try {
    transforms.flange_to_tool = as_transform(state.f_t_ee.pose);
    transforms.tool_to_stiffness = as_transform(state.ee_t_k.pose);
    transforms.received = std::chrono::steady_clock::now();
  } catch (const std::invalid_argument &) {
    // An invalid sample also invalidates the previous transform snapshot.
  }
  robot_transforms_.writeFromNonRT(transforms);
}

bool CartesianHybridController::read_state(Eigen::Vector3d & force)
{
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto position = state_interfaces_[positions_[i]].get_optional();
    const auto velocity = state_interfaces_[velocities_[i]].get_optional();
    if (!position || !velocity || !std::isfinite(*position) || !std::isfinite(*velocity)) {
      return false;
    }
    q_[q_index_[i]] = *position;
    dq_[v_index_[i]] = *velocity;
  }
  for (std::size_t i = 0; i < forces_.size(); ++i) {
    const auto value = state_interfaces_[forces_[i]].get_optional();
    if (!value || !std::isfinite(*value)) {
      return false;
    }
    force[i] = *value;
  }
  return true;
}

bool CartesianHybridController::active_joints_in_bounds() const
{
  const double q2 = q_[q_index_[joint2]];
  const double q4 = q_[q_index_[joint4]];
  return q2 > -1.8061 && q2 < 1.8061 && q4 > -3.0470 && q4 < -0.1469;
}

bool CartesianHybridController::stationary_at(const Joints & pose) const
{
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto index = q_index_[i];
    if (q_[index] < model_.lowerPositionLimit[index] ||
      q_[index] > model_.upperPositionLimit[index] ||
      std::abs(q_[index] - pose[i]) > pose_tolerance ||
      std::abs(dq_[v_index_[i]]) > stationary_speed)
    {
      return false;
    }
  }
  return active_joints_in_bounds();
}

bool CartesianHybridController::write_efforts(const Joints & command)
{
  bool success = true;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    success = command_interfaces_[efforts_[i]].set_value(command[i]) && success;
  }
  return success;
}

auto CartesianHybridController::stop(Phase phase, double dt, double step) -> Result
{
  phase_ = phase;
  reference_ = 0.0;
  compression_ = 0.0;
  hybrid_.wrench_x = 0.0;
  publish_elapsed_ = 0.02;
  return ramp_down(dt, step);
}

CartesianHybridController::Result CartesianHybridController::ramp_down(double dt, double step)
{
  for (auto & torque : previous_) {
    torque -= std::clamp(torque, -step, step);
  }
  if (!write_efforts(previous_)) {
    write_efforts(Joints{});
    return Result::ERROR;
  }
  publish(dt);
  return Result::OK;
}

void CartesianHybridController::publish(double dt)
{
  publish_elapsed_ += dt;
  if (publish_elapsed_ < 0.02 || !telemetry_->trylock()) {
    return;
  }
  publish_elapsed_ = 0.0;
  auto & values = telemetry_->msg_.data;
  values[0] = elapsed_;
  values[1] = target_;
  values[2] = reference_;
  values[3] = measured_;
  values[4] = compression_;
  values[5] = tool_position_.x();
  values[6] = tool_position_.z();
  values[7] = static_cast<double>(phase_);
  std::copy(previous_.begin(), previous_.end(), values.begin() + 8);
  values[15] = vertical_speed_;
  values[16] = max_vertical_speed_;
  values[17] = hybrid_.reference_x;
  values[18] = hybrid_.reference_velocity;
  values[19] = hybrid_.measured_velocity;
  values[20] = hybrid_.wrench_x;
  telemetry_->unlockAndPublish();
}
}  // namespace fr3_contact_controller

PLUGINLIB_EXPORT_CLASS(
  fr3_contact_controller::CartesianHybridController, controller_interface::ControllerInterface)
