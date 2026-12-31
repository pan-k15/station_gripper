#include "robot_arm_hardware/mock_bus.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace robot_arm_hardware
{

MockBus::MockBus(std::vector<double> start_position, LoadModel load, Clock clock)
: position_(std::move(start_position)), load_(std::move(load)), clock_(std::move(clock)) {}

bool MockBus::open(const DriverConfig & config, std::string & error)
{
  if (position_.size() != config.joints.size()) {
    error = "the mock bus needs one start position per joint";
    return false;
  }
  config_ = config;
  const auto n = position_.size();
  velocity_.assign(n, 0.0);
  torque_.assign(n, 0.0);
  engaged_.assign(n, true);           // spring-applied brakes
  command_.assign(n, ActuatorCommand{});
  on_ = commanded_ = comms_lost = false;
  moved_at_ = TimePoint{};
  events_.push_back("open");
  return true;
}

void MockBus::close() {events_.push_back("close");}

bool MockBus::any_brake_released() const
{
  for (std::size_t i = 0; i < engaged_.size(); ++i) {
    if (config_.joints[i].brake_output && !engaged_[i]) {
      return true;
    }
  }
  return false;
}

bool MockBus::enable(bool on)
{
  if (on_ == on) {
    return true;
  }
  if (!on && any_brake_released()) {
    violations_.push_back("drives switched off with a brake released");
  }
  on_ = on;
  commanded_ = false;
  std::fill(velocity_.begin(), velocity_.end(), 0.0);
  events_.push_back(on ? "drives on" : "drives off");
  return true;
}

bool MockBus::read(std::vector<ActuatorFeedback> & feedback)
{
  const auto now = clock_.now();
  if (comms_loss_after.count() > 0.0 && moved_at_ != TimePoint{} &&
    now - moved_at_ > comms_loss_after)
  {
    comms_lost = true;
  }
  if (comms_lost) {
    return true;                      // like a real bus: silence, not an error
  }
  if (on_) {
    load_(position_, torque_);
  } else {
    std::fill(torque_.begin(), torque_.end(), 0.0);
  }
  for (std::size_t i = 0; i < position_.size(); ++i) {
    const auto & j = config_.joints[i];
    feedback[i].position = j.motor_position(position_[i]);
    feedback[i].velocity = j.motor_velocity(velocity_[i]);
    feedback[i].torque = j.motor_torque(torque_[i]);
    feedback[i].fault = static_cast<int>(i) == faulty_joint;
    feedback[i].stamp = now;
  }
  return true;
}

bool MockBus::write(const std::vector<ActuatorCommand> & command)
{
  if (reject_writes) {
    return false;
  }
  if (comms_lost || !on_) {
    return true;
  }
  if (!commanded_) {
    events_.push_back("first command");
    last_write_ = clock_.now();
  }
  const auto now = clock_.now();
  const double dt = Seconds(now - last_write_).count();
  last_write_ = now;
  command_ = command;
  commanded_ = true;
  for (std::size_t i = 0; i < position_.size(); ++i) {
    const auto & j = config_.joints[i];
    const double wanted = j.joint_position(command[i].position);
    if (j.brake_output && engaged_[i]) {
      if (std::abs(wanted - position_[i]) > 1e-6) {
        violations_.push_back(j.name + " moved against its brake");
      }
      velocity_[i] = 0.0;
      continue;
    }
    if (moved_at_ == TimePoint{} && std::abs(wanted - position_[i]) > 1e-6) {
      moved_at_ = now;
    }
    velocity_[i] = dt > 0.0 ? (wanted - position_[i]) / dt : 0.0;
    position_[i] = wanted;
  }
  return true;
}

bool MockBus::set_brake(std::size_t joint, bool engaged)
{
  if (reject_brakes) {
    return false;
  }
  if (!engaged && !(on_ && commanded_)) {
    violations_.push_back("brake released without a hold command");
  }
  engaged_[joint] = engaged;
  events_.push_back((engaged ? "engage " : "release ") + config_.joints[joint].name);
  return true;
}

}  // namespace robot_arm_hardware
