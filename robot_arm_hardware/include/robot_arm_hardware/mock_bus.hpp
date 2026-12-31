#pragma once

#include <functional>
#include <string>
#include <vector>

#include "robot_arm_hardware/actuator_bus.hpp"

namespace robot_arm_hardware
{

/// Perfect drives without hardware. It also checks the brake rules and records what breaks them.
class MockBus : public ActuatorBus
{
public:
  /// Joint positions in, joint torques that carry the arm out.
  using LoadModel = std::function<void (const std::vector<double> &, std::vector<double> &)>;

  MockBus(std::vector<double> start_position, LoadModel load, Clock clock);

  bool open(const DriverConfig & config, std::string & error) override;
  void close() override;
  bool enable(bool on) override;
  bool read(std::vector<ActuatorFeedback> & feedback) override;
  bool write(const std::vector<ActuatorCommand> & command) override;
  bool set_brake(std::size_t joint, bool engaged) override;

  // Faults to inject
  bool comms_lost = false;            // no feedback any more, commands vanish unnoticed
  bool reject_brakes = false;
  bool reject_writes = false;
  int faulty_joint = -1;
  Seconds comms_loss_after{0.0};      // lose the comms this long after the first movement, 0 = never

  // What happened
  const std::vector<std::string> & events() const {return events_;}
  const std::vector<std::string> & violations() const {return violations_;}
  const std::vector<ActuatorCommand> & last_command() const {return command_;}

private:
  bool any_brake_released() const;

  std::vector<double> position_, velocity_, torque_;
  LoadModel load_;
  Clock clock_;
  DriverConfig config_;
  bool on_ = false;
  bool commanded_ = false;
  TimePoint last_write_{}, moved_at_{};
  std::vector<bool> engaged_;
  std::vector<ActuatorCommand> command_;
  std::vector<std::string> events_, violations_;
};

}  // namespace robot_arm_hardware
