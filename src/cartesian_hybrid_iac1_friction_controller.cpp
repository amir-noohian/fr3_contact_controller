// IAC1E2 friction variant based on zichen929/contact-control-franka-ros2 (Apache-2.0).
#include "fr3_contact_controller/cartesian_hybrid_iac1_friction_controller.hpp"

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
constexpr double max_compression = 10.0;
constexpr double force_integral_limit = 2.0;
constexpr std::array<const char *, 2> analytic_force_names{
  "fr3/analytic_tangential_force", "fr3/analytic_normal_force"};
constexpr std::pair<const char *, double Iac1FrictionTracking::*> iac1_parameters[]{
  {"x_offset_m", &Iac1FrictionTracking::x_offset},
  {"z_offset_m", &Iac1FrictionTracking::z_offset},
  {"nominal_angle_rad", &Iac1FrictionTracking::nominal_angle},
  {"initial_effective_angle_rad", &Iac1FrictionTracking::initial_angle},
  {"max_angle_offset_rad", &Iac1FrictionTracking::max_angle_offset},
  {"adaptation_gamma", &Iac1FrictionTracking::gamma},
  {"motion_kp", &Iac1FrictionTracking::kp},
  {"motion_kv", &Iac1FrictionTracking::kv},
  {"max_motion_acceleration_m_s2", &Iac1FrictionTracking::max_acceleration},
  {"model_difference_step_s", &Iac1FrictionTracking::difference_step},
  {"min_xz_singular_value_m_rad", &Iac1FrictionTracking::min_singular_value},
  {"max_x_speed_m_s", &Iac1FrictionTracking::max_x_speed},
  {"max_target_offset_m", &Iac1FrictionTracking::max_target_offset},
  {"max_task_wrench_N", &Iac1FrictionTracking::max_wrench},
  {"trajectory_duration_s", &Iac1FrictionTracking::trajectory_seconds},
  {"run_duration_s", &Iac1FrictionTracking::run_seconds},
  {"active_excursion_rad", &Iac1FrictionTracking::joint_excursion},
  {"friction_compensation_filter_time_s", &Iac1FrictionTracking::friction_filter_time},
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

namespace
{
Eigen::Vector2d normal(double angle)
{
  return {-std::sin(angle), std::cos(angle)};
}

Eigen::Matrix2d task_inertia(
  const pinocchio::Model & model, pinocchio::Data & data,
  const Eigen::Ref<const Eigen::VectorXd> & q, const Eigen::Matrix2d & inverse_jacobian,
  const std::array<int, 2> & active)
{
  const auto & full_mass = pinocchio::crba(model, data, q);
  const auto first = active[0];
  const auto second = active[1];
  // CRBA fills the upper triangle of the mass matrix.
  const double coupling = full_mass(std::min(first, second), std::max(first, second));
  Eigen::Matrix2d mass;
  mass << full_mass(first, first), coupling, coupling, full_mass(second, second);
  return inverse_jacobian.transpose() * mass * inverse_jacobian;
}
}  // namespace

bool Iac1FrictionTracking::valid(double max_z_speed, double max_tool_travel) const
{
  for (const double value : {
      max_angle_offset, max_acceleration, difference_step, min_singular_value,
      max_x_speed, max_target_offset, max_wrench, trajectory_seconds, run_seconds, joint_excursion})
  {
    if (!std::isfinite(value) || value <= 0.0) {
      return false;
    }
  }
  return std::isfinite(kp) && kp >= 0.0 && std::isfinite(kv) && kv >= 0.0 &&
         std::isfinite(gamma) && gamma >= 0.0 &&
         std::isfinite(friction_filter_time) && friction_filter_time >= 0.0 &&
         std::isfinite(nominal_angle) &&
         (gamma == 0.0 || (std::isfinite(initial_angle) &&
         std::abs(initial_angle - nominal_angle) <= max_angle_offset)) &&
         std::hypot(x_offset, z_offset) <= max_target_offset &&
         std::abs(z_offset) <= max_tool_travel && run_seconds >= trajectory_seconds &&
         1.875 * std::abs(x_offset) / trajectory_seconds <= max_x_speed &&
         1.875 * std::abs(z_offset) / trajectory_seconds <= max_z_speed;
}

void Iac1FrictionTracking::prepare(int nq, int nv)
{
  sample_q_.resize(nq);
  reduced_velocity_.setZero(nv);
  sample_jacobian_.resize(6, nv);
}

void Iac1FrictionTracking::reset(const Eigen::Vector2d & position)
{
  start = reference = position;
  reference_velocity.setZero();
  wrench.setZero();
  estimate = gamma == 0.0 ? nominal_angle : initial_angle;
  effective_angle = nominal_angle;
  estimate_rate = 0.0;
  friction_force_sample.setZero();
  friction_feedforward = 0.0;
  filtered_force_x_ = 0.0;
}

Eigen::Vector2d Iac1FrictionTracking::nominal_normal() const
{
  return normal(nominal_angle);
}

bool Iac1FrictionTracking::usable(const Eigen::Matrix2d & jacobian) const
{
  return jacobian.allFinite() && jacobian.jacobiSvd().singularValues()[1] >= min_singular_value;
}

Iac1FrictionStatus Iac1FrictionTracking::update(
  const pinocchio::Model & model, pinocchio::Data & data,
  const Eigen::VectorXd & q, const Eigen::Vector2d & active_velocity,
  const Eigen::Matrix2d & jacobian, const std::array<int, 2> & active_q,
  const std::array<int, 2> & active_v, pinocchio::FrameIndex flange_frame,
  const pinocchio::SE3 & flange_to_tool, const Eigen::Vector2d & position,
  double measured, double compression, double elapsed, bool first_contact,
  const Eigen::Vector2d & force, double dt)
{
  // Differentiate along the active joint velocities with the held joints fixed.
  std::array<Eigen::Matrix2d, 2> sampled_jacobian, sampled_inertia;
  for (std::size_t i = 0; i < sampled_jacobian.size(); ++i) {
    const double step = i == 0 ? -difference_step : difference_step;
    sample_q_ = q;
    sample_q_[active_q[0]] += step * active_velocity.x();
    sample_q_[active_q[1]] += step * active_velocity.y();
    const Eigen::Ref<const Eigen::VectorXd> sample(sample_q_);
    pinocchio::computeJointJacobians(model, data, sample);
    const auto & flange = pinocchio::updateFramePlacement(model, data, flange_frame);
    const Eigen::Vector3d offset = flange.rotation() * flange_to_tool.translation();
    sample_jacobian_.setZero();
    pinocchio::getFrameJacobian(
      model, data, flange_frame, pinocchio::LOCAL_WORLD_ALIGNED, sample_jacobian_);
    for (std::size_t j = 0; j < active_v.size(); ++j) {
      const auto column = sample_jacobian_.col(active_v[j]);
      const Eigen::Vector3d linear = column.head<3>() + column.tail<3>().cross(offset);
      sampled_jacobian[i].col(j) << linear.x(), linear.z();
    }
    if (!usable(sampled_jacobian[i])) {
      return Iac1FrictionStatus::jacobian_limit;
    }
    sampled_inertia[i] = task_inertia(model, data, sample, sampled_jacobian[i].inverse(), active_v);
  }
  const Eigen::Vector2d jacobian_bias =
    (sampled_jacobian[1] - sampled_jacobian[0]) * active_velocity / (2.0 * difference_step);
  const Eigen::Matrix2d inertia_rate =
    (sampled_inertia[1] - sampled_inertia[0]) / (2.0 * difference_step);

  const Eigen::Matrix2d inverse = jacobian.inverse();
  const Eigen::Ref<const Eigen::VectorXd> configuration(q);
  const Eigen::Matrix2d inertia = task_inertia(model, data, configuration, inverse, active_v);
  reduced_velocity_[active_v[0]] = active_velocity.x();
  reduced_velocity_[active_v[1]] = active_velocity.y();
  const Eigen::Ref<const Eigen::VectorXd> reduced_velocity(reduced_velocity_);
  const auto & nonlinear = pinocchio::nonLinearEffects(model, data, configuration, reduced_velocity);
  const Eigen::Vector2d coriolis(nonlinear[active_v[0]], nonlinear[active_v[1]]);
  const Eigen::Vector2d bias = inverse.transpose() * coriolis - inertia * jacobian_bias;

  const Eigen::Vector2d velocity = jacobian * active_velocity;
  const Eigen::Vector2d tangent(std::cos(nominal_angle), std::sin(nominal_angle));
  if (gamma > 0.0) {
    const double correction = gamma * tangent.dot(inertia * velocity);
    if (first_contact) {
      estimate = initial_angle + correction;
    }
    effective_angle = estimate - correction;
  }
  if (!std::isfinite(effective_angle) || std::abs(effective_angle - nominal_angle) > max_angle_offset) {
    return Iac1FrictionStatus::angle_limit;
  }

  const double s = std::clamp(elapsed / trajectory_seconds, 0.0, 1.0);
  const double blend = s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
  const double speed = 30.0 * s * s * (1.0 - s) * (1.0 - s) / trajectory_seconds;
  const double acceleration =
    60.0 * s * (1.0 - s) * (1.0 - 2.0 * s) / (trajectory_seconds * trajectory_seconds);
  const Eigen::Vector2d offset(x_offset, z_offset);
  reference = start + blend * offset;
  reference_velocity = speed * offset;
  Eigen::Vector2d requested_acceleration =
    acceleration * offset + kp * (reference - position) + kv * (reference_velocity - velocity);
  if (tangent_motion_only) {
    const double tangential_acceleration = tangent.dot(requested_acceleration);
    requested_acceleration = tangential_acceleration * tangent;
  }
  if (!requested_acceleration.allFinite() || requested_acceleration.norm() > max_acceleration) {
    return Iac1FrictionStatus::acceleration_limit;
  }

  const Eigen::Vector2d motion = inertia * requested_acceleration;
  const Eigen::Vector2d effective_normal = normal(effective_angle);
  if (gamma > 0.0) {
    // The estimator assumes the tangential load is canceled by feedforward.
    estimate_rate = gamma * tangent.dot(
      motion + inertia_rate * velocity + effective_normal * (measured - compression));
  }
  wrench = bias + motion - compression * effective_normal;
  if (compensate_friction) {
    friction_force_sample = force;
    if (friction_filter_time > 0.0) {
      const double alpha = -std::expm1(-dt / friction_filter_time);
      filtered_force_x_ += alpha * (force.x() - filtered_force_x_);
    } else {
      filtered_force_x_ = force.x();
    }
    // The measured force is environment-on-tool. Oppose drag during the +X sweep.
    friction_feedforward = std::max(0.0, -filtered_force_x_);
    wrench.x() += friction_feedforward;
  }
  if (!std::isfinite(estimate_rate) || !wrench.allFinite()) {
    return Iac1FrictionStatus::invalid;
  }
  return wrench.norm() <= max_wrench ? Iac1FrictionStatus::ok : Iac1FrictionStatus::wrench_limit;
}

CartesianHybridIac1FrictionController::Callback CartesianHybridIac1FrictionController::on_init()
{
  auto_declare<std::string>("force_sensor", "fr3_tcp");
  auto_declare<std::string>("flange_frame", "fr3_link8");
  auto_declare<std::string>("robot_state_topic", "/franka_robot_state_broadcaster/robot_state");
  auto_declare<std::vector<double>>("flange_to_tool", {});
  auto_declare<std::vector<double>>("tool_to_stiffness", {});
  auto_declare<bool>("require_contact_pose", false);
  auto_declare<std::vector<double>>(
    "contact_pose", {-0.0675195, 0.396815, 0.0480358, -1.59451, -0.0303511, 2.00252, 0.828859});
  auto_declare<double>("force_target", 3.0);
  auto_declare<std::string>("force_feedback_mode", "magnitude");
  auto_declare<double>("max_measured_force", 12.0);
  auto_declare<double>("max_vertical_speed", 0.5);
  auto_declare<double>("force_kp", 1.0);
  auto_declare<double>("force_ki", 0.0);
  for (const auto & [name, field] : iac1_parameters) {
    auto_declare<double>(name, iac1_.*field);
  }
  auto_declare<bool>("motion_tangent_only", iac1_.tangent_motion_only);
  auto_declare<bool>("friction_compensation_enabled", iac1_.compensate_friction);
  auto_declare<bool>("friction_compensation_use_analytic_force", false);
  auto_declare<double>("force_ramp", 2.0);
  auto_declare<double>("contact_loss", 0.25);
  return Callback::SUCCESS;
}

auto CartesianHybridIac1FrictionController::command_interface_configuration() const -> Configuration
{
  Configuration config{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joints_) {
    config.names.push_back(joint + "/effort");
  }
  return config;
}

auto CartesianHybridIac1FrictionController::state_interface_configuration() const -> Configuration
{
  Configuration config{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joints_) {
    config.names.push_back(joint + "/position");
    config.names.push_back(joint + "/velocity");
  }
  for (const auto * axis : {"/force.x", "/force.y", "/force.z"}) {
    config.names.push_back(sensor_ + axis);
  }
  if (iac1_.compensate_friction && use_analytic_force_) {
    config.names.insert(config.names.end(), analytic_force_names.begin(), analytic_force_names.end());
  }
  return config;
}

auto CartesianHybridIac1FrictionController::on_configure(const State &) -> Callback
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
    const auto feedback_mode = node->get_parameter("force_feedback_mode").as_string();
    if (feedback_mode != "magnitude" && feedback_mode != "normal") {
      throw std::invalid_argument("force_feedback_mode must be 'magnitude' or 'normal'");
    }
    use_normal_force_feedback_ = feedback_mode == "normal";
    target_ = node->get_parameter("force_target").as_double();
    max_measured_force_ = node->get_parameter("max_measured_force").as_double();
    max_vertical_speed_ = node->get_parameter("max_vertical_speed").as_double();
    kp_ = node->get_parameter("force_kp").as_double();
    force_ki_ = node->get_parameter("force_ki").as_double();
    ramp_ = node->get_parameter("force_ramp").as_double();
    contact_loss_ = node->get_parameter("contact_loss").as_double();
    for (const auto & [name, field] : iac1_parameters) {
      iac1_.*field = node->get_parameter(name).as_double();
    }
    if (!iac1_.valid(max_vertical_speed_, max_tool_travel)) {
      throw std::invalid_argument("Invalid IAC1 trajectory, estimator gains, friction settings, or limits");
    }
    duration_ = iac1_.run_seconds;
    iac1_.tangent_motion_only = node->get_parameter("motion_tangent_only").as_bool();
    iac1_.compensate_friction = node->get_parameter("friction_compensation_enabled").as_bool();
    use_analytic_force_ =
      node->get_parameter("friction_compensation_use_analytic_force").as_bool();
    for (const double value : {target_, kp_, force_ki_, duration_, ramp_, contact_loss_}) {
      if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument("Force and timing parameters must be finite and nonnegative");
      }
    }
    if (sensor_.empty() || pose.size() != joints_.size() || target_ < 0.5 || target_ > 10.0 ||
      ramp_ <= 0.0 || contact_loss_ > target_)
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
    iac1_.prepare(model_.nq, model_.nv);
    auto publisher = rclcpp::create_publisher<Telemetry>(
      *node, "~/force_tracking", rclcpp::QoS(10));
    telemetry_ = std::make_unique<realtime_tools::RealtimePublisher<Telemetry>>(publisher);
    telemetry_->lock();
    telemetry_->msg_.data.resize(32);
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
    RCLCPP_ERROR(node->get_logger(), "Cannot configure Cartesian hybrid IAC1 friction controller: %s", error.what());
    return Callback::ERROR;
  }
  return Callback::SUCCESS;
}

auto CartesianHybridIac1FrictionController::on_activate(const State &) -> Callback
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
    if (iac1_.compensate_friction && use_analytic_force_) {
      for (std::size_t i = 0; i < analytic_force_indices_.size(); ++i) {
        analytic_force_indices_[i] = find_interface(state_interfaces_, analytic_force_names[i]);
      }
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
  contact_start_ = 0.0;
  preload_ = 0.0;
  tool_position_.setZero();
  origin_.setZero();
  measured_ = 0.0;
  reference_ = 0.0;
  compression_ = 0.0;
  force_integral_ = 0.0;
  vertical_speed_ = 0.0;
  horizontal_speed_ = 0.0;
  publish_elapsed_ = 0.0;
  phase_ = Phase::taring;
  origin_pending_ = true;
  iac1_.reset(Eigen::Vector2d::Zero());
  return write_efforts(previous_) ? Callback::SUCCESS : Callback::ERROR;
}

auto CartesianHybridIac1FrictionController::on_deactivate(const State &) -> Callback
{
  previous_.fill(0.0);
  return write_efforts(previous_) ? Callback::SUCCESS : Callback::ERROR;
}

auto CartesianHybridIac1FrictionController::update(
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
  Eigen::Vector2d planar_force(force.x(), force.z());
  const bool analytic_feedback = iac1_.compensate_friction && use_analytic_force_;
  if (analytic_feedback && !read_analytic_force(planar_force)) {
    return stop(Phase::invalid_state, dt, step);
  }
  const Eigen::Vector2d planar_position(tool_position_.x(), tool_position_.z());
  Eigen::Vector2d tared_force = planar_force - tare_;
  if (!update_force_feedback(tared_force)) {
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
  Eigen::Matrix2d active_jacobian;
  planar_jacobian.row(1) = z_jacobian;
  active_jacobian.col(0) = planar_jacobian.col(active_v[0]);
  active_jacobian.col(1) = planar_jacobian.col(active_v[1]);
  if (!iac1_.usable(active_jacobian)) {
    return stop(Phase::jacobian_limit, dt, step);
  }
  horizontal_speed_ = planar_jacobian.row(0).dot(dq_);
  if (!std::isfinite(horizontal_speed_) || std::abs(horizontal_speed_) > iac1_.max_x_speed) {
    return stop(Phase::x_speed_limit, dt, step);
  }

  if (origin_pending_) {
    origin_ = tool_position_;
    origin_pending_ = false;
    iac1_.reset(planar_position);
  }
  const Eigen::Vector3d displacement = tool_position_ - origin_;
  bool outside_workspace = std::hypot(displacement.x(), displacement.z()) > max_tool_travel;
  if (contact_confirmed_) {
    const double x_travel = planar_position.x() - iac1_.start.x();
    outside_workspace = std::abs(displacement.z()) > max_tool_travel ||
      x_travel < std::min(0.0, iac1_.x_offset) - max_tool_travel ||
      x_travel > std::max(0.0, iac1_.x_offset) + max_tool_travel;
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
      // The simulator interfaces already report the load in the reconstructed base plane.
      if (analytic_feedback) {
        tare_.setZero();
      } else {
        tare_ = tare_sum_ / tare_time_;
      }
      tared_force = planar_force - tare_;
      if (!update_force_feedback(tared_force)) {
        return stop(Phase::force_limit, dt, step);
      }
      phase_ = Phase::force_control;
      phase_elapsed_ = 0.0;
      const double preload_signal = iac1_.nominal_normal().dot(tared_force);
      preload_ = std::clamp(preload_signal, 0.0, 10.0);
      handoff_effort_ = previous_;
      origin_ = tool_position_;
      iac1_.reset(planar_position);
    } else if (phase_elapsed_ >= tare_timeout) {
      return stop(Phase::tare_timeout, dt, step);
    }
  }

  reference_ = 0.0;
  if (phase_ == Phase::force_control) {
    const auto status = update_iac1(
      planar_position, tared_force, active_jacobian, active_v, dt);
    if (status != Phase::force_control) {
      return stop(status, dt, step);
    }
  } else {
    compression_ = 0.0;
  }
  const double blend = smooth_step(phase_elapsed_ / transition_duration);
  Joints command{};
  bool active_limited = false;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const double position_error = start_[i] - q_[q_index_[i]];
    const bool active = active_joint(i);
    const double excursion = active ? iac1_.joint_excursion : 0.08;
    if (std::abs(position_error) > excursion) {
      return stop(Phase::joint_limit, dt, step);
    }
    const double velocity = dq_[v_index_[i]];
    double raw = hold_kp[i] * position_error - hold_kd[i] * velocity;
    if (active && phase_ == Phase::force_control) {
      const auto index = v_index_[i];
      const double force_effort = iac1_.wrench.dot(planar_jacobian.col(index));
      raw = handoff_effort_[i] + blend * (force_effort - handoff_effort_[i]);
    }
    if (!std::isfinite(raw)) {
      return stop(Phase::invalid_state, dt, step);
    }
    const double bounded = std::clamp(raw, -effort_limit[i], effort_limit[i]);
    command[i] = std::clamp(bounded, previous_[i] - step, previous_[i] + step);
    active_limited |= active && command[i] != raw;
  }

  if (!write_efforts(command)) {
    write_efforts(Joints{});
    return Result::ERROR;
  }
  previous_ = command;
  publish(dt);
  if (contact_confirmed_ && blend >= 1.0 && !active_limited) {
    if (iac1_.gamma > 0.0) {
      iac1_.estimate += dt * iac1_.estimate_rate;
    }
    const double force_error = reference_ - measured_;
    if (compression_ < max_compression || force_error < 0.0) {
      force_integral_ = std::clamp(
        force_integral_ + force_ki_ * dt * force_error, -force_integral_limit, force_integral_limit);
    }
  }
  return Result::OK;
}

CartesianHybridIac1FrictionController::Phase CartesianHybridIac1FrictionController::update_iac1(
  const Eigen::Vector2d & position, const Eigen::Vector2d & force,
  const Eigen::Matrix2d & jacobian, const std::array<int, 2> & active_v, double dt)
{
  const Eigen::Vector2d normal = iac1_.nominal_normal();
  bool first_contact = false;
  if (!contact_confirmed_) {
    if (phase_elapsed_ > 0.0) {
      contact_time_ = normal.dot(force) >= 0.5 ? contact_time_ + dt : 0.0;
    }
    first_contact = contact_time_ >= 0.03;
    if (first_contact) {
      contact_confirmed_ = true;
      contact_start_ = phase_elapsed_;
      iac1_.reset(position);
      if (std::abs(position.y() + iac1_.z_offset - origin_.z()) > max_tool_travel) {
        return Phase::workspace_limit;
      }
    } else if (phase_elapsed_ >= 4.0 || (position - iac1_.start).norm() >= no_contact_travel) {
      return Phase::no_contact;
    }
  }

  if (!contact_confirmed_) {
    reference_ = preload_ + smooth_step(phase_elapsed_ / ramp_) * (target_ - preload_);
    compression_ = reference_;
    iac1_.wrench = -compression_ * normal;
    return iac1_.wrench.norm() <= iac1_.max_wrench ? Phase::force_control : Phase::wrench_limit;
  }

  if (measured_ < contact_loss_) {
    return Phase::contact_lost;
  }
  const double elapsed = phase_elapsed_ - contact_start_;
  if (elapsed >= duration_) {
    return Phase::complete;
  }
  reference_ = target_;
  const double raw_compression = reference_ + kp_ * (reference_ - measured_) + force_integral_;
  if (!std::isfinite(raw_compression)) {
    return Phase::invalid_state;
  }
  // IAC1E2 uses signed compression with an upper bound.
  compression_ = std::min(raw_compression, max_compression);
  const Eigen::Vector2d active_velocity(dq_[active_v[0]], dq_[active_v[1]]);
  switch (iac1_.update(
      model_, *data_, q_, active_velocity, jacobian, {q_index_[joint2], q_index_[joint4]},
      active_v, flange_frame_, flange_to_tool_, position, measured_, compression_, elapsed,
      first_contact, force, dt))
  {
    case Iac1FrictionStatus::ok:
      return Phase::force_control;
    case Iac1FrictionStatus::jacobian_limit:
      return Phase::jacobian_limit;
    case Iac1FrictionStatus::angle_limit:
      return Phase::angle_limit;
    case Iac1FrictionStatus::acceleration_limit:
      return Phase::acceleration_limit;
    case Iac1FrictionStatus::wrench_limit:
      return Phase::wrench_limit;
    case Iac1FrictionStatus::invalid:
      return Phase::invalid_state;
  }
  return Phase::invalid_state;
}

void CartesianHybridIac1FrictionController::cache_robot_transforms(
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

bool CartesianHybridIac1FrictionController::read_state(Eigen::Vector3d & force)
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

bool CartesianHybridIac1FrictionController::update_force_feedback(
  const Eigen::Vector2d & tared_force)
{
  const double magnitude = tared_force.norm();
  measured_ = use_normal_force_feedback_ ? iac1_.nominal_normal().dot(tared_force) : magnitude;
  return std::isfinite(magnitude) && magnitude <= max_measured_force_;
}

bool CartesianHybridIac1FrictionController::active_joints_in_bounds() const
{
  const double q2 = q_[q_index_[joint2]];
  const double q4 = q_[q_index_[joint4]];
  return q2 > -1.8061 && q2 < 1.8061 && q4 > -3.0470 && q4 < -0.1469;
}

bool CartesianHybridIac1FrictionController::stationary_at(const Joints & pose) const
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

bool CartesianHybridIac1FrictionController::write_efforts(const Joints & command)
{
  bool success = true;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    success = command_interfaces_[efforts_[i]].set_value(command[i]) && success;
  }
  return success;
}

auto CartesianHybridIac1FrictionController::stop(Phase phase, double dt, double step) -> Result
{
  phase_ = phase;
  reference_ = 0.0;
  compression_ = 0.0;
  force_integral_ = 0.0;
  iac1_.wrench.setZero();
  iac1_.friction_feedforward = 0.0;
  publish_elapsed_ = 0.02;
  return ramp_down(dt, step);
}

auto CartesianHybridIac1FrictionController::ramp_down(double dt, double step) -> Result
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

void CartesianHybridIac1FrictionController::publish(double dt)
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
  const auto reported_phase = phase_ == Phase::force_control && !contact_confirmed_ ?
    Phase::seeking_contact : phase_;
  values[7] = static_cast<double>(reported_phase);
  std::copy(previous_.begin(), previous_.end(), values.begin() + 8);
  values[15] = vertical_speed_;
  values[16] = max_vertical_speed_;
  values[17] = iac1_.reference.x();
  values[18] = iac1_.reference_velocity.x();
  values[19] = horizontal_speed_;
  values[20] = iac1_.wrench.x();
  values[21] = iac1_.reference.y();
  values[22] = iac1_.reference_velocity.y();
  values[23] = iac1_.wrench.y();
  values[24] = iac1_.effective_angle;
  values[25] = iac1_.estimate;
  values[26] = iac1_.estimate_rate;
  values[27] = iac1_.nominal_angle;
  values[28] = iac1_.friction_force_sample.x();
  values[29] = iac1_.friction_force_sample.y();
  values[30] = iac1_.friction_feedforward;
  values[31] = 0.0;  // Feedforward direction in the base X/Z plane (+X).
  telemetry_->unlockAndPublish();
}

bool CartesianHybridIac1FrictionController::read_analytic_force(Eigen::Vector2d & force) const
{
  for (std::size_t i = 0; i < analytic_force_indices_.size(); ++i) {
    const auto component = state_interfaces_[analytic_force_indices_[i]].get_optional();
    if (!component || !std::isfinite(*component) || (i == 1 && *component < 0.0)) {
      return false;
    }
    force[i] = *component;
  }
  return true;
}

}  // namespace fr3_contact_controller

PLUGINLIB_EXPORT_CLASS(
  fr3_contact_controller::CartesianHybridIac1FrictionController, controller_interface::ControllerInterface)
