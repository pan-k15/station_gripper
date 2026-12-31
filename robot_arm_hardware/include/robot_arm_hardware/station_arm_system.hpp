#pragma once

#include <memory>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>

#include "robot_arm_hardware/arm_driver.hpp"

namespace robot_arm_hardware
{

/// ros2_control plugin. A thin layer: the behaviour is in ArmDriver.
class StationArmSystem : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using return_type = hardware_interface::return_type;

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override;

  /// The velocity command is a feed-forward to the position command, so it cannot be claimed alone.
  return_type prepare_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override;
  return_type perform_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override;

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  struct Claim { bool position = false; bool velocity = false; };

  std::vector<Claim> claims_after(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) const;
  void publish_state();

  std::unique_ptr<ArmDriver> driver_;
  std::vector<std::string> position_name_, velocity_name_, effort_name_;
  std::vector<double> position_, velocity_;
  std::vector<Claim> claims_;         // cleared on activation, commands count only when claimed
};

}  // namespace robot_arm_hardware
