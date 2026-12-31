#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <linux/can.h>

#include "robot_arm_hardware/actuator_bus.hpp"

namespace robot_arm_hardware
{

/// Non-blocking raw SocketCAN socket.
class CanSocket
{
public:
  CanSocket() = default;
  ~CanSocket() {close();}
  CanSocket(const CanSocket &) = delete;
  CanSocket & operator=(const CanSocket &) = delete;

  bool open(const std::string & interface, std::string & error);
  void close();
  bool send(const can_frame & frame);
  /// One waiting frame, or nothing.
  std::optional<can_frame> receive();

private:
  int fd_ = -1;
};

/// Skeleton for the real drives. The transport works, the frames are TODO, so open() refuses to run.
class TemplateBus : public ActuatorBus
{
public:
  explicit TemplateBus(Clock clock)
  : clock_(std::move(clock)) {}

  bool open(const DriverConfig & config, std::string & error) override;
  void close() override;
  bool enable(bool on) override;
  bool read(std::vector<ActuatorFeedback> & feedback) override;
  bool write(const std::vector<ActuatorCommand> & command) override;
  bool set_brake(std::size_t joint, bool engaged) override;

private:
  // TODO(actuator model): fill in these four, then set kProtocolReady in template_bus.cpp.
  std::optional<can_frame> encode_enable(const JointConfig & joint, bool on) const;
  std::optional<can_frame> encode_command(
    const JointConfig & joint, const ActuatorCommand & command) const;
  std::optional<can_frame> encode_brake(const JointConfig & joint, bool engaged) const;
  /// Fill `feedback` and return true when the frame is feedback from this joint.
  bool decode_feedback(
    const JointConfig & joint, const can_frame & frame, ActuatorFeedback & feedback) const;

  Clock clock_;
  DriverConfig config_;
  CanSocket socket_;
};

}  // namespace robot_arm_hardware
