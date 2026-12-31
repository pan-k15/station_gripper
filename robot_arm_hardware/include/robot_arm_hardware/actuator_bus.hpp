#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "robot_arm_hardware/types.hpp"

namespace robot_arm_hardware
{

/// Motor side of the gear: rad, rad/s, Nm.
struct ActuatorCommand
{
  double position = 0.0;
  double velocity = 0.0;
  double torque_ff = 0.0;             // separate torque feed-forward, never part of the position
};

struct ActuatorFeedback
{
  double position = 0.0;
  double velocity = 0.0;
  double torque = 0.0;
  bool fault = false;
  TimePoint stamp{};                  // arrival time of the last frame of this joint
};

/// The actuator protocol. Every call must return without blocking. Joints are indexed as in the config.
class ActuatorBus
{
public:
  virtual ~ActuatorBus() = default;

  virtual bool open(const DriverConfig & config, std::string & error) = 0;
  virtual void close() = 0;
  /// Switch all drives on or off. A drive that is switched on must hold still until its first command.
  virtual bool enable(bool on) = 0;
  /// Update the joints that sent new frames and leave the others, with their old stamp, as they are.
  virtual bool read(std::vector<ActuatorFeedback> & feedback) = 0;
  virtual bool write(const std::vector<ActuatorCommand> & command) = 0;
  virtual bool set_brake(std::size_t joint, bool engaged) = 0;
};

}  // namespace robot_arm_hardware
