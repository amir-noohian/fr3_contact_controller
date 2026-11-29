#pragma once

#include <array>
#include <cstddef>
#include <memory>

#include <control_msgs/msg/joint_controller_state.hpp>
#include <controller_interface/controller_interface.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <realtime_tools/realtime_publisher.hpp>

namespace fr3_contact_controller
{
class JointController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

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

  bool write_efforts(const JointEfforts & efforts);
};
}  // namespace fr3_contact_controller
