#include "robot_arm_hardware/template_bus.hpp"

#include <fcntl.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace robot_arm_hardware
{
namespace
{
// Set to true once the TODOs below are filled in and tested against one drive on the bench.
constexpr bool kProtocolReady = false;
}  // namespace

bool CanSocket::open(const std::string & interface, std::string & error)
{
  close();
  const auto failed = [&](const std::string & what) {
      error = what + " '" + interface + "': " + std::strerror(errno);
      close();
      return false;
    };
  if (interface.empty() || interface.size() >= IFNAMSIZ) {
    error = "invalid CAN interface name '" + interface + "'";
    return false;
  }
  fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (fd_ < 0) {
    return failed("cannot create a CAN socket for");
  }
  ifreq request{};
  std::memcpy(request.ifr_name, interface.c_str(), interface.size());
  if (::ioctl(fd_, SIOCGIFINDEX, &request) < 0) {
    return failed("cannot find CAN interface");
  }
  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = request.ifr_ifindex;
  if (::bind(fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
    return failed("cannot bind to CAN interface");
  }
  return true;
}

void CanSocket::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool CanSocket::send(const can_frame & frame)
{
  return fd_ >= 0 && ::write(fd_, &frame, sizeof(frame)) == static_cast<ssize_t>(sizeof(frame));
}

std::optional<can_frame> CanSocket::receive()
{
  can_frame frame{};
  if (fd_ < 0 || ::read(fd_, &frame, sizeof(frame)) != static_cast<ssize_t>(sizeof(frame))) {
    return std::nullopt;
  }
  return frame;
}

bool TemplateBus::open(const DriverConfig & config, std::string & error)
{
  config_ = config;
  if (!socket_.open(config.can_interface, error)) {
    return false;
  }
  if (!kProtocolReady) {
    error = "the CAN frames of the actuators are not implemented yet, see template_bus.cpp";
    socket_.close();
    return false;
  }
  return true;
}

void TemplateBus::close() {socket_.close();}

bool TemplateBus::enable(bool on)
{
  bool ok = true;
  for (const auto & joint : config_.joints) {
    const auto frame = encode_enable(joint, on);
    ok = frame && socket_.send(*frame) && ok;
  }
  return ok;
}

bool TemplateBus::read(std::vector<ActuatorFeedback> & feedback)
{
  // bounded, so that a flooded bus cannot hold up the control loop
  for (std::size_t n = 0; n < 16 * config_.joints.size(); ++n) {
    const auto frame = socket_.receive();
    if (!frame) {
      break;
    }
    for (std::size_t i = 0; i < config_.joints.size(); ++i) {
      if (decode_feedback(config_.joints[i], *frame, feedback[i])) {
        feedback[i].stamp = clock_.now();
        break;
      }
    }
  }
  return true;                        // silence shows up as old stamps
}

bool TemplateBus::write(const std::vector<ActuatorCommand> & command)
{
  bool ok = true;
  for (std::size_t i = 0; i < config_.joints.size(); ++i) {
    const auto frame = encode_command(config_.joints[i], command[i]);
    ok = frame && socket_.send(*frame) && ok;
  }
  return ok;
}

bool TemplateBus::set_brake(std::size_t joint, bool engaged)
{
  const auto frame = encode_brake(config_.joints[joint], engaged);
  return frame && socket_.send(*frame);
}

std::optional<can_frame> TemplateBus::encode_enable(const JointConfig &, bool) const
{
  // TODO(actuator model): enable and disable frame. Also set the CAN watchdog of the drive to 50 ms.
  return std::nullopt;
}

std::optional<can_frame> TemplateBus::encode_command(
  const JointConfig &, const ActuatorCommand &) const
{
  // TODO(actuator model): position, velocity and torque feed-forward in the units of the drive.
  return std::nullopt;
}

std::optional<can_frame> TemplateBus::encode_brake(const JointConfig &, bool) const
{
  // TODO(actuator model): switch joint.brake_output. No power must mean engaged.
  return std::nullopt;
}

bool TemplateBus::decode_feedback(
  const JointConfig &, const can_frame &, ActuatorFeedback &) const
{
  // TODO(actuator model): position, velocity, torque and fault bits. Unwrap a single-turn encoder here.
  return false;
}

}  // namespace robot_arm_hardware
