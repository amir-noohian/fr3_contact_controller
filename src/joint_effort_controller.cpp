#include <algorithm>
#include <array>
#include <cmath>

#include <string>

#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <control_msgs/msg/joint_controller_state.hpp>
#include <rclcpp/create_publisher.hpp>
#include <realtime_tools/realtime_publisher.hpp>

namespace fr3_joint_controller
{

class JointEffortController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override
  {
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    controller_interface::InterfaceConfiguration config{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};

    for (int joint = 1; joint <= 7; ++joint) {
      config.names.push_back("fr3_joint" + std::to_string(joint) + "/effort");
    }
    return config;
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    controller_interface::InterfaceConfiguration config{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};

    for (int joint = 1; joint <= 7; ++joint) {
      const auto name = "fr3_joint" + std::to_string(joint);
      config.names.push_back(name + "/position");
      config.names.push_back(name + "/velocity");
    }
    return config;
  }


controller_interface::CallbackReturn on_configure(
  const rclcpp_lifecycle::State &) override
{
  using CallbackReturn = controller_interface::CallbackReturn;
  const auto logger = get_node()->get_logger();

  try {
    model_ = pinocchio::Model{};
    pinocchio::urdf::buildModelFromXML(get_robot_description(), model_);

    if (model_.nq != 7 || model_.nv != 7) {
      RCLCPP_ERROR(logger, "Expected a fixed-base FR3 model with seven arm joints");
      return CallbackReturn::ERROR;
    }

    for (std::size_t i = 0; i < model_q_index_.size(); ++i) {
      const auto name = "fr3_joint" + std::to_string(i + 1);
      if (!model_.existJointName(name)) {
        RCLCPP_ERROR(logger, "Pinocchio model is missing %s", name.c_str());
        return CallbackReturn::ERROR;
      }

      const auto & joint = model_.joints[model_.getJointId(name)];
      if (joint.nq() != 1 || joint.nv() != 1) {
        RCLCPP_ERROR(logger, "Expected one position and velocity for %s", name.c_str());
        return CallbackReturn::ERROR;
      }

      model_q_index_[i] = joint.idx_q();
      model_v_index_[i] = joint.idx_v();
    }

    model_.gravity.setZero();
    model_data_ = std::make_unique<pinocchio::Data>(model_);
    q_.setZero(model_.nq);
    dq_.setZero(model_.nv);
    desired_ddq_.setZero(model_.nv);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(logger, "Could not configure Pinocchio: %s", error.what());
    return CallbackReturn::ERROR;
  }

  auto publisher = rclcpp::create_publisher<TrackingState>(
  *get_node(), "~/joint2_tracking", rclcpp::QoS(10));
  tracking_publisher_ =
    std::make_unique<realtime_tools::RealtimePublisher<TrackingState>>(publisher);

  RCLCPP_INFO(logger, "Configured the seven-joint Pinocchio model");
  return CallbackReturn::SUCCESS;
}


controller_interface::CallbackReturn on_activate(
  const rclcpp_lifecycle::State &) override
{
  using CallbackReturn = controller_interface::CallbackReturn;

  const auto find_index = [](const auto & interfaces, const std::string & name) {
    const auto found = std::find_if(
      interfaces.begin(), interfaces.end(),
      [&name](const auto & interface) { return interface.get_name() == name; });
    return static_cast<std::size_t>(found - interfaces.begin());
  };

  for (std::size_t i = 0; i < hold_position_.size(); ++i) {
    const auto joint = "fr3_joint" + std::to_string(i + 1);

    position_index_[i] = find_index(state_interfaces_, joint + "/position");
    velocity_index_[i] = find_index(state_interfaces_, joint + "/velocity");
    effort_index_[i] = find_index(command_interfaces_, joint + "/effort");

    if (position_index_[i] == state_interfaces_.size() ||
      velocity_index_[i] == state_interfaces_.size() ||
      effort_index_[i] == command_interfaces_.size())
    {
      return CallbackReturn::ERROR;
    }

    const auto position = state_interfaces_[position_index_[i]].get_optional();
    const auto velocity = state_interfaces_[velocity_index_[i]].get_optional();
    if (!position || !velocity || !std::isfinite(*position) || !std::isfinite(*velocity)) {
      return CallbackReturn::ERROR;
    }

    hold_position_[i] = *position;
  }

  // Enable activation after the effort update and deactivation are implemented.
  elapsed_seconds_ = 0.0;
  tracking_ticks_ = 0.0;
    previous_effort_.fill(0.0);
    return write_efforts(previous_effort_) ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}


controller_interface::CallbackReturn on_deactivate(
  const rclcpp_lifecycle::State &) override
{
  using CallbackReturn = controller_interface::CallbackReturn;

  previous_effort_.fill(0.0);
  return write_efforts(previous_effort_) ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

controller_interface::return_type update(
  const rclcpp::Time & time, const rclcpp::Duration & period) override
{
  using Result = controller_interface::return_type;

  constexpr double hold_kp = 10.0;  // Nm/rad
  constexpr double hold_kd = 2.0;   // Nm per rad/s
  constexpr double tracking_kp = 10.0;  // 1/s²
  constexpr double tracking_kd = 2.0;   // 1/s
  constexpr JointEfforts effort_limit{2.0, 2.0, 2.0, 2.0, 1.0, 1.0, 1.0};
  constexpr double slew_limit = 10.0;  // Nm/s

  constexpr std::size_t moving_joint = 1;  // FR3 joint 2.
  constexpr double pi = 3.14159265358979323846;
  constexpr double amplitude = 2.0 * pi / 180.0;
  constexpr double duration = 6.0;
  constexpr double omega = pi / duration;

  const double dt = period.seconds();
  if (dt <= 0.0) {
    return Result::OK;
  }

  elapsed_seconds_ = std::min(elapsed_seconds_ + dt, duration);
  const double phase = omega * elapsed_seconds_;
  const double s = elapsed_seconds_ < duration ? std::sin(phase) : 0.0;
  const double c = std::cos(phase);
  const double s2 = s * s;
  const double offset = amplitude * s2 * s2;
  const double reference_velocity = 4.0 * amplitude * omega * s2 * s * c;
  const double reference_acceleration =
    4.0 * amplitude * omega * omega * s2 * (3.0 * c * c - s2);

  JointEfforts command{};
  for (std::size_t i = 0; i < command.size(); ++i) {
    const auto position = state_interfaces_[position_index_[i]].get_optional();
    const auto velocity = state_interfaces_[velocity_index_[i]].get_optional();
    if (!position || !velocity || !std::isfinite(*position) || !std::isfinite(*velocity)) {
      write_efforts(JointEfforts{});
      return Result::ERROR;
    }

    q_[model_q_index_[i]] = *position;
    dq_[model_v_index_[i]] = *velocity;
    command[i] = hold_kp * (hold_position_[i] - *position) - hold_kd * *velocity;
  }

  const auto q_index = model_q_index_[moving_joint];
  const auto v_index = model_v_index_[moving_joint];
  const double position_error = hold_position_[moving_joint] + offset - q_[q_index];
  const double velocity_error = reference_velocity - dq_[v_index];

  desired_ddq_[v_index] =
    reference_acceleration + tracking_kp * position_error + tracking_kd * velocity_error;

  const auto & model_effort = pinocchio::rnea(model_, *model_data_, q_, dq_, desired_ddq_);
  command[moving_joint] = model_effort[v_index];

  const double max_step = slew_limit * std::min(dt, 0.001);
  for (std::size_t i = 0; i < command.size(); ++i) {
    if (!std::isfinite(command[i])) {
      write_efforts(JointEfforts{});
      return Result::ERROR;
    }

    const double bounded = std::clamp(command[i], -effort_limit[i], effort_limit[i]);
    command[i] = std::clamp(
      bounded, previous_effort_[i] - max_step, previous_effort_[i] + max_step);
  }

  if (!write_efforts(command)) {
    write_efforts(JointEfforts{});
    return Result::ERROR;
  }

  previous_effort_ = command;

  if (++tracking_ticks_ == 20) {
    tracking_ticks_ = 0;

    TrackingState sample;
    sample.header.stamp = time;
    sample.set_point = hold_position_[moving_joint] + offset;
    sample.process_value = q_[q_index];
    sample.process_value_dot = dq_[v_index];
    sample.error = position_error;
    sample.time_step = dt;
    sample.command = command[moving_joint];
    tracking_publisher_->try_publish(sample);
  }

  return Result::OK;
}

private:
  std::array<double, 7> hold_position_{};
  std::array<std::size_t, 7> position_index_{};
  std::array<std::size_t, 7> velocity_index_{};
  std::array<std::size_t, 7> effort_index_{};
  double elapsed_seconds_{0.0};

  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> model_data_;
  std::array<int, 7> model_q_index_{};
  std::array<int, 7> model_v_index_{};
  Eigen::VectorXd q_, dq_, desired_ddq_;

  using TrackingState = control_msgs::msg::JointControllerState;
  std::unique_ptr<realtime_tools::RealtimePublisher<TrackingState>> tracking_publisher_;
  unsigned int tracking_ticks_{0};

  using JointEfforts = std::array<double, 7>;
  JointEfforts previous_effort_{};

  bool write_efforts(const JointEfforts & efforts)
  {
    bool success = true;
    for (std::size_t i = 0; i < efforts.size(); ++i) {
      if (!command_interfaces_[effort_index_[i]].set_value(efforts[i])) {
        success = false;
      }
    }
    return success;

}

};

}  // namespace fr3_joint_controller

PLUGINLIB_EXPORT_CLASS(
  fr3_joint_controller::JointEffortController,
  controller_interface::ControllerInterface)