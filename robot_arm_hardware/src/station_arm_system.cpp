#include "robot_arm_hardware/station_arm_system.hpp"

#include <algorithm>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <hardware_interface/lexical_casts.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

#include "robot_arm_hardware/mock_bus.hpp"
#include "robot_arm_hardware/template_bus.hpp"

namespace robot_arm_hardware
{
namespace
{

using hardware_interface::HW_IF_EFFORT;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;

/// package://name/path to a file path. Other values are returned as they are.
std::string resolve(const std::string & uri)
{
  const std::string scheme = "package://";
  if (uri.rfind(scheme, 0) != 0) {
    return uri;
  }
  const auto rest = uri.substr(scheme.size());
  const auto slash = rest.find('/');
  if (slash == std::string::npos) {
    throw std::runtime_error("'" + uri + "' names no file");
  }
  return ament_index_cpp::get_package_share_directory(rest.substr(0, slash)) + rest.substr(slash);
}

std::vector<std::string> names(const std::vector<hardware_interface::InterfaceInfo> & interfaces)
{
  std::vector<std::string> out;
  for (const auto & i : interfaces) {
    out.push_back(i.name);
  }
  std::sort(out.begin(), out.end());
  return out;
}

}  // namespace

StationArmSystem::CallbackReturn StationArmSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & info = get_hardware_info();
  const auto parameter = [&](const std::string & key, const std::string & fallback) {
      const auto it = info.hardware_parameters.find(key);
      return it == info.hardware_parameters.end() || it->second.empty() ? fallback : it->second;
    };
  const auto logger = get_logger();

  try {
    auto config = load_config(
      resolve(parameter("config_file", "package://robot_arm_hardware/config/actuators.yaml")));
    config.can_interface = parameter("can_interface", config.can_interface);

    // Same joints as the URDF, in the order of the URDF. The tighter limit of the two counts.
    std::vector<JointConfig> joints;
    std::vector<std::string> joint_names;
    std::vector<double> start;
    for (const auto & joint : info.joints) {
      const auto it = std::find_if(
        config.joints.begin(), config.joints.end(),
        [&](const auto & j) {return j.name == joint.name;});
      if (it == config.joints.end()) {
        throw std::runtime_error("'" + joint.name + "' is not in the actuator config");
      }
      if (names(joint.command_interfaces) !=
        std::vector<std::string>{HW_IF_POSITION, HW_IF_VELOCITY} ||
        names(joint.state_interfaces) !=
        std::vector<std::string>{HW_IF_EFFORT, HW_IF_POSITION, HW_IF_VELOCITY})
      {
        throw std::runtime_error(
                joint.name + " needs the command interfaces position and velocity, and the state "
                "interfaces position, velocity and effort");
      }
      auto j = *it;
      const auto limit = info.limits.find(joint.name);
      if (limit != info.limits.end()) {
        const auto & l = limit->second;
        if (l.has_position_limits) {
          j.lower = std::max(j.lower, l.min_position);
          j.upper = std::min(j.upper, l.max_position);
        }
        if (l.has_velocity_limits) {
          j.max_velocity = std::min(j.max_velocity, l.max_velocity);
        }
        if (l.has_effort_limits) {
          j.max_effort = std::min(j.max_effort, l.max_effort);
        }
      }
      joints.push_back(j);
      joint_names.push_back(j.name);
      double initial = 0.0;
      for (const auto & s : joint.state_interfaces) {
        if (s.name == HW_IF_POSITION && !s.initial_value.empty()) {
          initial = hardware_interface::stod(s.initial_value);
        }
      }
      start.push_back(initial);
      position_name_.push_back(j.name + "/" + HW_IF_POSITION);
      velocity_name_.push_back(j.name + "/" + HW_IF_VELOCITY);
      effort_name_.push_back(j.name + "/" + HW_IF_EFFORT);
    }
    if (joints.size() != config.joints.size()) {
      throw std::runtime_error("the actuator config has joints that ros2_control does not know");
    }
    config.joints = joints;

    const Clock clock;
    auto gravity = std::make_shared<GravityModel>(info.original_xml, joint_names);
    std::shared_ptr<ActuatorBus> bus;
    const auto type = parameter("bus", "");
    if (type == "mock") {
      auto mock = std::make_shared<MockBus>(
        start, [gravity](const auto & q, auto & torque) {gravity->compute(q, torque);}, clock);
      mock->comms_loss_after =
        Seconds(hardware_interface::stod(parameter("mock_comms_loss_after", "0.0")));
      bus = mock;
    } else if (type == "template") {
      bus = std::make_shared<TemplateBus>(clock);
    } else {
      throw std::runtime_error("parameter 'bus' must be mock or template, not '" + type + "'");
    }
    const auto log = [logger](Level level, const std::string & text) {
        switch (level) {
          case Level::info: RCLCPP_INFO(logger, "%s", text.c_str()); break;
          case Level::warn: RCLCPP_WARN(logger, "%s", text.c_str()); break;
          case Level::error: RCLCPP_ERROR(logger, "%s", text.c_str()); break;
        }
      };
    driver_ = std::make_unique<ArmDriver>(config, bus, gravity, clock, log);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "%s", e.what());
    return CallbackReturn::ERROR;
  }
  position_.assign(info.joints.size(), 0.0);
  velocity_.assign(info.joints.size(), 0.0);
  claims_.assign(info.joints.size(), Claim{});
  return CallbackReturn::SUCCESS;
}

StationArmSystem::CallbackReturn StationArmSystem::on_configure(const rclcpp_lifecycle::State &)
{
  return driver_->open() ? CallbackReturn::SUCCESS : CallbackReturn::FAILURE;
}

StationArmSystem::CallbackReturn StationArmSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!driver_->activate()) {
    // still idle: refused before anything moved. Otherwise it went through a fault.
    return driver_->state() == ArmDriver::State::idle ?
           CallbackReturn::FAILURE : CallbackReturn::ERROR;
  }
  publish_state();
  // ros2_control leaves the controllers active when only the hardware was deactivated. Such a
  // controller would carry on with its old trajectory, so it has to be started again first.
  if (std::any_of(claims_.begin(), claims_.end(), [](const Claim & c) {return c.position;})) {
    RCLCPP_WARN(get_logger(), "holding still: restart the controllers that were active before");
  }
  claims_.assign(claims_.size(), Claim{});
  for (std::size_t i = 0; i < position_.size(); ++i) {
    set_command(position_name_[i], driver_->command()[i]);
    set_command(velocity_name_[i], 0.0);
  }
  return CallbackReturn::SUCCESS;
}

StationArmSystem::CallbackReturn StationArmSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  return driver_->deactivate() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

StationArmSystem::CallbackReturn StationArmSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  driver_->close();
  return CallbackReturn::SUCCESS;
}

StationArmSystem::CallbackReturn StationArmSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  driver_->close();
  return CallbackReturn::SUCCESS;
}

StationArmSystem::CallbackReturn StationArmSystem::on_error(const rclcpp_lifecycle::State &)
{
  driver_->close();                   // waits for the brakes, then switches the drives off
  return CallbackReturn::SUCCESS;     // back to unconfigured, can be configured again
}

std::vector<StationArmSystem::Claim> StationArmSystem::claims_after(
  const std::vector<std::string> & start, const std::vector<std::string> & stop) const
{
  auto claims = claims_;
  const auto apply = [&](const std::vector<std::string> & keys, bool value) {
      for (const auto & key : keys) {
        for (std::size_t i = 0; i < claims.size(); ++i) {
          if (key == position_name_[i]) {
            claims[i].position = value;
          } else if (key == velocity_name_[i]) {
            claims[i].velocity = value;
          }
        }
      }
    };
  apply(stop, false);
  apply(start, true);
  return claims;
}

StationArmSystem::return_type StationArmSystem::prepare_command_mode_switch(
  const std::vector<std::string> & start, const std::vector<std::string> & stop)
{
  const auto claims = claims_after(start, stop);
  for (std::size_t i = 0; i < claims.size(); ++i) {
    if (claims[i].velocity && !claims[i].position) {
      RCLCPP_ERROR(
        get_logger(), "%s is only a feed-forward, claim %s with it",
        velocity_name_[i].c_str(), position_name_[i].c_str());
      return return_type::ERROR;
    }
  }
  return return_type::OK;
}

StationArmSystem::return_type StationArmSystem::perform_command_mode_switch(
  const std::vector<std::string> & start, const std::vector<std::string> & stop)
{
  claims_ = claims_after(start, stop);
  for (std::size_t i = 0; i < claims_.size(); ++i) {
    if (!claims_[i].position) {
      set_command(position_name_[i], driver_->command()[i]);
    }
    if (!claims_[i].velocity) {
      set_command(velocity_name_[i], 0.0);
    }
  }
  return return_type::OK;
}

StationArmSystem::return_type StationArmSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  const bool ok = driver_->read();
  publish_state();
  return ok ? return_type::OK : return_type::ERROR;
}

StationArmSystem::return_type StationArmSystem::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  for (std::size_t i = 0; i < position_.size(); ++i) {
    // unclaimed: hold the last command
    position_[i] =
      claims_[i].position ? get_command<double>(position_name_[i]) : driver_->command()[i];
    velocity_[i] = claims_[i].velocity ? get_command<double>(velocity_name_[i]) : 0.0;
  }
  return driver_->write(position_, velocity_) ? return_type::OK : return_type::ERROR;
}

void StationArmSystem::publish_state()
{
  for (std::size_t i = 0; i < position_name_.size(); ++i) {
    set_state(position_name_[i], driver_->position()[i]);
    set_state(velocity_name_[i], driver_->velocity()[i]);
    set_state(effort_name_[i], driver_->effort()[i]);
  }
}

}  // namespace robot_arm_hardware

PLUGINLIB_EXPORT_CLASS(
  robot_arm_hardware::StationArmSystem, hardware_interface::SystemInterface)
