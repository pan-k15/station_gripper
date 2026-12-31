#include "robot_arm_hardware/arm_driver.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace robot_arm_hardware
{
namespace
{
constexpr Seconds kPollPeriod{0.002};
// Longest time step the speed limit accepts, so that a stalled control loop cannot cause a jump.
constexpr double kMaxStep = 0.05;
// Room for the jitter of the control loop.
constexpr double kSpeedMargin = 1.2;
}  // namespace

ArmDriver::ArmDriver(
  DriverConfig config, std::shared_ptr<ActuatorBus> bus, std::shared_ptr<GravityModel> gravity,
  Clock clock, LogFunction log)
: config_(std::move(config)), bus_(std::move(bus)), gravity_(std::move(gravity)),
  clock_(std::move(clock)), log_(std::move(log))
{
  const auto n = config_.joints.size();
  feedback_.resize(n);
  output_.resize(n);
  for (auto * v : {&position_, &velocity_, &effort_, &target_, &gravity_torque_, &speed_, &still_}) {
    v->assign(n, 0.0);
  }
}

ArmDriver::~ArmDriver() {close();}

bool ArmDriver::open()
{
  std::string error;
  if (!bus_->open(config_, error)) {
    log_(Level::error, "cannot open the actuator bus: " + error);
    bus_->close();
    return false;
  }
  feedback_.assign(feedback_.size(), ActuatorFeedback{});
  if (!engage_brakes()) {
    bus_->close();
    return false;
  }
  if (!bus_->enable(false)) {
    log_(Level::error, "cannot switch the drives off");
    bus_->close();
    return false;
  }
  drives_on_ = false;
  hold_commanded_ = false;
  state_ = State::idle;
  return true;
}

bool ArmDriver::activate()
{
  if (state_ != State::idle) {
    log_(Level::error, "activate: the driver is not idle");
    return false;
  }
  // Fresh feedback from every joint, or the hold position would be a guess.
  const auto start = clock_.now();
  const auto fresh = [&] {
      return std::all_of(
        feedback_.begin(), feedback_.end(), [&](const auto & f) {return f.stamp >= start;});
    };
  while (!(poll() && fresh())) {
    if (clock_.now() - start > config_.start_timeout) {
      log_(Level::error, "activate: no feedback from every joint, the brakes stay engaged");
      return false;
    }
    clock_.sleep(kPollPeriod);
  }
  for (std::size_t i = 0; i < feedback_.size(); ++i) {
    const auto & j = config_.joints[i];
    if (feedback_[i].fault || !std::isfinite(feedback_[i].position)) {
      log_(Level::error, "activate: " + j.name + " reports a fault, the brakes stay engaged");
      return false;
    }
    if (!(position_[i] >= j.lower - config_.start_tolerance &&
      position_[i] <= j.upper + config_.start_tolerance))
    {
      log_(
        Level::error, "activate: " + j.name + " is at " + std::to_string(position_[i]) +
        " rad, outside its limits. Check zero_offset. The brakes stay engaged");
      return false;
    }
  }

  target_ = position_;
  log_(Level::info, "drives on");
  drives_on_ = true;
  if (!bus_->enable(true)) {
    fault("the drives did not switch on");
  } else if (!send(still_)) {
    fault("the hold command was not accepted");
  } else {
    log_(Level::info, "hold torque commanded");
    if (hold_for(config_.hold_time)) {
      if (!release_brakes()) {
        fault("a brake did not accept the release command");
      } else if (hold_for(config_.brake_release_time)) {
        state_ = State::active;
        log_(Level::info, "active");
        return true;
      }
    }
  }
  finish_stop();
  return false;
}

bool ArmDriver::read()
{
  if (state_ == State::fault || state_ == State::closed) {
    return false;
  }
  if (state_ == State::idle) {
    poll();                           // brakes engaged, drives off: nothing to protect
    return true;
  }
  if (!poll()) {
    fault("reading from the bus failed");
    return false;
  }
  return feedback_ok();
}

bool ArmDriver::write(const std::vector<double> & position, const std::vector<double> & velocity)
{
  if (state_ == State::idle) {
    return true;                      // brakes engaged: commands are ignored
  }
  if (state_ != State::active) {
    return false;
  }
  const double dt = std::clamp(Seconds(clock_.now() - last_write_).count(), 0.0, kMaxStep);
  for (std::size_t i = 0; i < target_.size(); ++i) {
    const auto & j = config_.joints[i];
    const double last = target_[i];
    const double wanted = std::isfinite(position[i]) ? position[i] : last;
    // a joint that started just outside its limits may stay there, but not go further out
    const double inside = std::clamp(wanted, std::min(j.lower, last), std::max(j.upper, last));
    const double step = kSpeedMargin * j.max_velocity * dt;
    target_[i] = std::clamp(inside, last - step, last + step);
    speed_[i] = std::isfinite(velocity[i]) && inside == wanted ?
      std::clamp(velocity[i], -j.max_velocity, j.max_velocity) : 0.0;
  }
  if (!send(speed_)) {
    fault("writing to the bus failed");
    return false;
  }
  return true;
}

bool ArmDriver::deactivate()
{
  if (state_ == State::idle) {
    return true;
  }
  if (state_ != State::active) {
    return false;
  }
  if (!send(still_)) {
    fault("the hold command was not accepted");
    return false;
  }
  if (!engage_brakes()) {
    fault("a brake did not accept the engage command");
    return false;
  }
  if (!hold_for(config_.brake_engage_time)) {
    return false;
  }
  if (!bus_->enable(false)) {
    fault("the drives did not switch off");
    return false;
  }
  drives_on_ = false;
  hold_commanded_ = false;
  log_(Level::info, "drives off");
  state_ = State::idle;
  return true;
}

void ArmDriver::finish_stop()
{
  if (!drives_on_) {
    return;
  }
  // The bus may be broken, so keep holding as well as it lets us and ignore failures.
  const auto end = clock_.now() + config_.brake_engage_time;
  while (clock_.now() < end) {
    poll();
    send(still_);
    clock_.sleep(kPollPeriod);
  }
  if (!brakes_confirmed_ && !engage_brakes()) {
    log_(
      Level::error, "BRAKES NOT CONFIRMED: the drives stay on so that the arm does not drop. "
      "Support the arm and cut the power");
    return;
  }
  bus_->enable(false);
  drives_on_ = false;
  hold_commanded_ = false;
  log_(Level::info, "drives off");
}

void ArmDriver::close()
{
  if (state_ == State::closed) {
    return;
  }
  if (state_ == State::active) {
    deactivate();
  }
  if (state_ == State::fault) {
    finish_stop();
  }
  bus_->close();
  state_ = State::closed;
}

bool ArmDriver::poll()
{
  if (!bus_->read(feedback_)) {
    return false;
  }
  for (std::size_t i = 0; i < feedback_.size(); ++i) {
    if (feedback_[i].stamp == TimePoint{} || !std::isfinite(feedback_[i].position)) {
      continue;                       // nothing usable yet, keep the last good values
    }
    const auto & j = config_.joints[i];
    position_[i] = j.joint_position(feedback_[i].position);
    velocity_[i] = j.joint_velocity(feedback_[i].velocity);
    effort_[i] = j.joint_torque(feedback_[i].torque);
  }
  return true;
}

bool ArmDriver::feedback_ok()
{
  const auto now = clock_.now();
  for (std::size_t i = 0; i < feedback_.size(); ++i) {
    const auto & f = feedback_[i];
    const auto & name = config_.joints[i].name;
    if (now - f.stamp > config_.feedback_timeout) {
      fault("comms loss: no feedback from " + name);
      return false;
    }
    if (f.fault) {
      fault(name + " reports a fault");
      return false;
    }
    if (!std::isfinite(f.position)) {
      fault(name + " reports an invalid position");
      return false;
    }
  }
  return true;
}

bool ArmDriver::send(const std::vector<double> & velocity)
{
  gravity_->compute(position_, gravity_torque_);
  for (std::size_t i = 0; i < output_.size(); ++i) {
    const auto & j = config_.joints[i];
    output_[i].position = j.motor_position(target_[i]);
    output_[i].velocity = j.motor_velocity(velocity[i]);
    output_[i].torque_ff =
      j.motor_torque(std::clamp(gravity_torque_[i], -j.max_effort, j.max_effort));
  }
  last_write_ = clock_.now();
  if (!bus_->write(output_)) {
    return false;
  }
  hold_commanded_ = drives_on_;
  return true;
}

bool ArmDriver::hold_for(Seconds time)
{
  const auto end = clock_.now() + time;
  while (clock_.now() < end) {
    clock_.sleep(kPollPeriod);
    if (!poll()) {
      fault("reading from the bus failed");
      return false;
    }
    if (!feedback_ok()) {
      return false;
    }
    if (!send(still_)) {
      fault("the hold command was not accepted");
      return false;
    }
  }
  return true;
}

bool ArmDriver::engage_brakes()
{
  brakes_confirmed_ = true;
  for (std::size_t i = 0; i < config_.joints.size(); ++i) {
    if (!config_.joints[i].brake_output) {
      continue;
    }
    const auto & name = config_.joints[i].name;
    if (bus_->set_brake(i, true)) {
      log_(Level::info, "brake " + name + " engaged");
    } else {
      log_(Level::error, "brake " + name + " did not accept the engage command");
      brakes_confirmed_ = false;      // still try the others
    }
  }
  return brakes_confirmed_;
}

bool ArmDriver::release_brakes()
{
  if (!drives_on_ || !hold_commanded_) {
    log_(Level::error, "brakes stay engaged: there is no hold command");
    return false;
  }
  brakes_confirmed_ = false;
  for (std::size_t i = 0; i < config_.joints.size(); ++i) {
    if (!config_.joints[i].brake_output) {
      continue;
    }
    if (!bus_->set_brake(i, false)) {
      return false;
    }
    log_(Level::info, "brake " + config_.joints[i].name + " released");
  }
  return true;
}

void ArmDriver::fault(const std::string & reason)
{
  state_ = State::fault;
  engage_brakes();                    // first the brakes, then the message
  target_ = position_;
  log_(Level::error, "FAULT: " + reason);
}

}  // namespace robot_arm_hardware
