#pragma once

#include <memory>
#include <string>
#include <vector>

#include "robot_arm_hardware/actuator_bus.hpp"
#include "robot_arm_hardware/gravity_model.hpp"
#include "robot_arm_hardware/types.hpp"

namespace robot_arm_hardware
{

/// Everything between ros2_control and the bus: units, limits, gravity feed-forward, watchdog, brakes.
///
/// Brake rules, kept in this class only:
///  - a brake is released only while the drives are on and a hold command has been accepted;
///  - the arm gets nothing but hold commands while a brake is engaged;
///  - brakes engage before the drives switch off, and at once on a fault or a comms loss.
class ArmDriver
{
public:
  enum class State { closed, idle, active, fault };

  ArmDriver(
    DriverConfig config, std::shared_ptr<ActuatorBus> bus, std::shared_ptr<GravityModel> gravity,
    Clock clock, LogFunction log);
  ~ArmDriver();

  bool open();
  /// Hold the measured pose, then release the brakes. Blocks for about hold_time + brake_release_time.
  bool activate();
  /// False on a comms loss or drive fault. The brakes are then already engaged.
  bool read();
  /// Joint side. Commands are limited in range and speed; NaN keeps the last value.
  bool write(const std::vector<double> & position, const std::vector<double> & velocity);
  /// Engage the brakes, then switch the drives off. Blocks for brake_engage_time.
  bool deactivate();
  /// Second half of a stop after a fault: wait for the brakes, then switch the drives off.
  void finish_stop();
  void close();

  State state() const {return state_;}
  const std::vector<double> & position() const {return position_;}
  const std::vector<double> & velocity() const {return velocity_;}
  const std::vector<double> & effort() const {return effort_;}
  /// Last position sent to the drives.
  const std::vector<double> & command() const {return target_;}

private:
  bool poll();
  bool feedback_ok();
  bool send(const std::vector<double> & velocity);
  bool hold_for(Seconds time);
  bool engage_brakes();
  bool release_brakes();
  void fault(const std::string & reason);

  DriverConfig config_;
  std::shared_ptr<ActuatorBus> bus_;
  std::shared_ptr<GravityModel> gravity_;
  Clock clock_;
  LogFunction log_;

  State state_ = State::closed;
  bool drives_on_ = false;
  bool hold_commanded_ = false;
  bool brakes_confirmed_ = false;     // every engage command was accepted by the bus
  TimePoint last_write_{};
  std::vector<ActuatorFeedback> feedback_;
  std::vector<ActuatorCommand> output_;
  std::vector<double> position_, velocity_, effort_, target_, gravity_torque_, speed_, still_;
};

}  // namespace robot_arm_hardware
