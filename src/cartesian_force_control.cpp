#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/create_publisher.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace fr3_joint_controller
{
namespace
{
using Joints = std::array<double, 7>;
using Telemetry = std_msgs::msg::Float64MultiArray;
constexpr std::size_t joint2 = 1;
constexpr std::size_t joint4 = 3;
constexpr Joints hold_kp{600, 0, 600, 0, 250, 150, 50};
constexpr Joints hold_kd{50, 0, 50, 0, 30, 25, 15};
constexpr Joints effort_limit{12, 12, 12, 12, 5, 5, 5};

enum class Phase {
  taring, seeking_contact, regulating, complete, invalid_state, force_limit,
  workspace_limit, joint_limit, jacobian_limit, no_contact, contact_lost, speed_limit
};

bool active_joint(std::size_t i)
{
  return i == joint2 || i == joint4;
}

pinocchio::SE3 read_transform(const std::vector<double> & pose)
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
}  // namespace

class CartesianForceController : public controller_interface::ControllerInterface
{
  using Callback = controller_interface::CallbackReturn;
  using Result = controller_interface::return_type;
  using Configuration = controller_interface::InterfaceConfiguration;
  using State = rclcpp_lifecycle::State;

public:
  Callback on_init() override
  {
    auto_declare<std::string>("force_sensor", "fr3_tcp");
    auto_declare<std::string>("flange_frame", "fr3_link8");
    auto_declare<std::vector<double>>("flange_to_tool", {});
    auto_declare<std::vector<double>>("tool_to_stiffness", {});
    auto_declare<std::vector<double>>(
      "contact_pose", {-0.0675195, 0.396815, 0.0480358, -1.59451, -0.0303511, 2.00252, 0.828859});
    auto_declare<double>("force_target", 2.0);
    auto_declare<double>("force_kp", 0.2);
    auto_declare<double>("force_ki", 0.5);
    auto_declare<double>("run_duration", 6.0);
    auto_declare<double>("force_ramp", 2.0);
    auto_declare<double>("contact_loss", 0.5);
    return Callback::SUCCESS;
  }

  Configuration command_interface_configuration() const override
  {
    Configuration config{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & joint : joints_) {
      config.names.push_back(joint + "/effort");
    }
    return config;
  }

  Configuration state_interface_configuration() const override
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

  Callback on_configure(const State &) override
  {
    const auto node = get_node();
    try {
      sensor_ = node->get_parameter("force_sensor").as_string();
      const auto flange = node->get_parameter("flange_frame").as_string();
      flange_to_tool_ = read_transform(node->get_parameter("flange_to_tool").as_double_array());
      tool_to_stiffness_ = read_transform(node->get_parameter("tool_to_stiffness").as_double_array());
      const auto pose = node->get_parameter("contact_pose").as_double_array();
      target_ = node->get_parameter("force_target").as_double();
      kp_ = node->get_parameter("force_kp").as_double();
      ki_ = node->get_parameter("force_ki").as_double();
      duration_ = node->get_parameter("run_duration").as_double();
      ramp_ = node->get_parameter("force_ramp").as_double();
      contact_loss_ = node->get_parameter("contact_loss").as_double();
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

      model_ = pinocchio::Model{};
      pinocchio::urdf::buildModelFromXML(get_robot_description(), model_);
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
      telemetry_->msg_.data.resize(15);
      telemetry_->unlock();
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node->get_logger(), "Cannot configure Cartesian force controller: %s", error.what());
      return Callback::ERROR;
    }
    return Callback::SUCCESS;
  }

  Callback on_activate(const State &) override
  {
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
    if (!read_state(force) || !at_contact_pose()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Start stationary and within 0.02 rad of contact_pose");
      return Callback::ERROR;
    }

    previous_.fill(0.0);
    tare_sum_.setZero();
    tare_.setZero();
    tare_time_ = 0.0;
    elapsed_ = 0.0;
    contact_time_ = 0.0;
    integral_ = 0.0;
    preload_ = 0.0;
    tool_position_.setZero();
    origin_.setZero();
    measured_ = 0.0;
    reference_ = 0.0;
    compression_ = 0.0;
    publish_elapsed_ = 0.0;
    phase_ = Phase::taring;
    return write_efforts(previous_) ? Callback::SUCCESS : Callback::ERROR;
  }

  Callback on_deactivate(const State &) override
  {
    previous_.fill(0.0);
    return write_efforts(previous_) ? Callback::SUCCESS : Callback::ERROR;
  }

  Result update(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    const double dt = period.seconds();
    if (dt <= 0.0) {
      return Result::OK;
    }
    const double step = 100.0 * std::min(dt, 0.001);
    if (phase_ >= Phase::complete) {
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

    // Shift the flange Jacobian to the tool point without changing the world-aligned axes.
    const Eigen::Vector3d offset = tool_position_ - flange.translation();
    Eigen::Matrix<double, 1, 7> z_jacobian;
    for (Eigen::Index i = 0; i < z_jacobian.size(); ++i) {
      z_jacobian[i] = jacobian_(2, i) + jacobian_.col(i).tail<3>().cross(offset).z();
    }
    if (!z_jacobian.allFinite() ||
      std::hypot(z_jacobian[v_index_[joint2]], z_jacobian[v_index_[joint4]]) < 0.05)
    {
      return stop(Phase::jacobian_limit, dt, step);
    }
    if (std::abs((z_jacobian * dq_).value()) > 0.02) {
      return stop(Phase::speed_limit, dt, step);
    }

    if (phase_ == Phase::taring) {
      measured_ = force.z();
      if (std::abs(measured_) > 12.0) {
        return stop(Phase::force_limit, dt, step);
      }
      if (!at_contact_pose()) {
        return stop(Phase::joint_limit, dt, step);
      }
      tare_sum_ += force * dt;
      tare_time_ += dt;
      if (tare_time_ >= 0.25) {
        tare_ = tare_sum_ / tare_time_;
        preload_ = std::clamp(force.z() - tare_.z(), 0.0, 10.0);
        origin_ = tool_position_;
        for (std::size_t i = 0; i < joints_.size(); ++i) {
          start_[i] = q_[q_index_[i]];
        }
        phase_ = Phase::seeking_contact;
      }
      publish(dt);
      return Result::OK;
    }

    elapsed_ += dt;
    measured_ = force.z() - tare_.z();
    if (std::abs(measured_) > 12.0) {
      return stop(Phase::force_limit, dt, step);
    }
    const Eigen::Vector3d displacement = tool_position_ - origin_;
    if (std::hypot(displacement.x(), displacement.z()) > 0.02) {
      return stop(Phase::workspace_limit, dt, step);
    }
    if (!active_joints_in_bounds()) {
      return stop(Phase::joint_limit, dt, step);
    }

    if (phase_ == Phase::seeking_contact) {
      contact_time_ = measured_ >= 0.5 ? contact_time_ + dt : 0.0;
      if (contact_time_ >= 0.03) {
        phase_ = Phase::regulating;
      } else if (elapsed_ >= 4.0 || std::abs(displacement.z()) >= 0.01) {
        return stop(Phase::no_contact, dt, step);
      }
    }
    if (elapsed_ >= duration_) {
      return stop(Phase::complete, dt, step);
    }
    if (phase_ == Phase::regulating && measured_ < contact_loss_) {
      // Falling below the contact threshold during the planned unload ends the run.
      return stop(elapsed_ >= duration_ - ramp_ ? Phase::complete : Phase::contact_lost, dt, step);
    }

    const double s = std::clamp(std::min(elapsed_, duration_ - elapsed_) / ramp_, 0.0, 1.0);
    reference_ = preload_ + s * s * (3.0 - 2.0 * s) * (target_ - preload_);
    const double error = reference_ - measured_;
    const double raw_force = reference_ + kp_ * error + integral_;
    if (!std::isfinite(raw_force)) {
      return stop(Phase::invalid_state, dt, step);
    }
    compression_ = std::clamp(raw_force, 0.0, 10.0);
    Joints command{};
    bool active_limited = false;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const double position_error = start_[i] - q_[q_index_[i]];
      const bool active = active_joint(i);
      if (std::abs(position_error) > (active ? 0.10 : 0.08)) {
        return stop(Phase::joint_limit, dt, step);
      }
      const double raw = active ? -compression_ * z_jacobian[v_index_[i]] :
        hold_kp[i] * position_error - hold_kd[i] * dq_[v_index_[i]];
      if (!std::isfinite(raw)) {
        return stop(Phase::invalid_state, dt, step);
      }
      const double bounded = std::clamp(raw, -effort_limit[i], effort_limit[i]);
      command[i] = std::clamp(bounded, previous_[i] - step, previous_[i] + step);
      active_limited |= active && command[i] != raw;
    }

    const bool can_integrate = (raw_force > 0.0 && raw_force < 10.0) ||
      (raw_force >= 10.0 && error < 0.0) || (raw_force <= 0.0 && error > 0.0);
    if (phase_ == Phase::regulating && !active_limited && can_integrate) {
      integral_ = std::clamp(integral_ + ki_ * dt * error, -2.0, 2.0);
    }
    if (!write_efforts(command)) {
      write_efforts(Joints{});
      return Result::ERROR;
    }
    previous_ = command;
    publish(dt);
    return Result::OK;
  }

private:
  bool read_state(Eigen::Vector3d & force)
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

  bool active_joints_in_bounds() const
  {
    const double q2 = q_[q_index_[joint2]];
    const double q4 = q_[q_index_[joint4]];
    return q2 > -1.8061 && q2 < 1.8061 && q4 > -3.0470 && q4 < -0.1469;
  }

  bool at_contact_pose() const
  {
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      if (std::abs(q_[q_index_[i]] - contact_pose_[i]) > 0.02 ||
        std::abs(dq_[v_index_[i]]) > 0.02)
      {
        return false;
      }
    }
    return active_joints_in_bounds();
  }

  bool write_efforts(const Joints & command)
  {
    bool success = true;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      success = command_interfaces_[efforts_[i]].set_value(command[i]) && success;
    }
    return success;
  }

  Result stop(Phase phase, double dt, double step)
  {
    phase_ = phase;
    reference_ = 0.0;
    compression_ = 0.0;
    publish_elapsed_ = 0.02;
    return ramp_down(dt, step);
  }

  Result ramp_down(double dt, double step)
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

  void publish(double dt)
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
    telemetry_->unlockAndPublish();
  }

  std::string sensor_;
  std::array<std::string, 7> joints_;
  std::array<std::size_t, 7> positions_{}, velocities_{}, efforts_{};
  std::array<std::size_t, 3> forces_{};
  std::array<int, 7> q_index_{}, v_index_{};
  Joints contact_pose_{}, start_{}, previous_{};
  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> data_;
  pinocchio::FrameIndex flange_frame_{};
  pinocchio::SE3 flange_to_tool_{pinocchio::SE3::Identity()};
  pinocchio::SE3 tool_to_stiffness_{pinocchio::SE3::Identity()};
  Eigen::VectorXd q_, dq_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian_;
  Eigen::Vector3d tare_sum_, tare_, tool_position_, origin_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Telemetry>> telemetry_;
  Phase phase_{Phase::taring};
  double target_{}, kp_{}, ki_{}, duration_{}, ramp_{}, contact_loss_{};
  double tare_time_{}, elapsed_{}, contact_time_{}, integral_{}, preload_{};
  double measured_{}, reference_{}, compression_{}, publish_elapsed_{};
};
}  // namespace fr3_joint_controller

PLUGINLIB_EXPORT_CLASS(
  fr3_joint_controller::CartesianForceController, controller_interface::ControllerInterface)
