#pragma once

#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace robot_arm_hardware
{

using TimePoint = std::chrono::steady_clock::time_point;
using Seconds = std::chrono::duration<double>;

/// Time source. Tests replace it, so that they can check timing without waiting.
struct Clock
{
  std::function<TimePoint()> now = [] {return std::chrono::steady_clock::now();};
  std::function<void(Seconds)> sleep = [](Seconds s) {std::this_thread::sleep_for(s);};
};

enum class Level { info, warn, error };
using LogFunction = std::function<void (Level, const std::string &)>;

/// Settings of one joint. Angles in rad, torques in Nm, all on the joint side of the gear.
struct JointConfig
{
  std::string name;
  int can_id = 0;
  double gear_ratio = 1.0;            // motor turns per joint turn
  int direction = 1;                  // +1, or -1 when the motor turns against the joint
  double zero_offset = 0.0;           // joint angle the drive reports at the zero pose
  double lower = 0.0;
  double upper = 0.0;
  double max_velocity = 0.0;
  double max_effort = 0.0;
  std::optional<int> brake_output;    // empty: no brake on this joint

  double joint_position(double motor) const {return direction * motor / gear_ratio - zero_offset;}
  double motor_position(double joint) const {return direction * gear_ratio * (joint + zero_offset);}
  double joint_velocity(double motor) const {return direction * motor / gear_ratio;}
  double motor_velocity(double joint) const {return direction * gear_ratio * joint;}
  double joint_torque(double motor) const {return direction * gear_ratio * motor;}
  double motor_torque(double joint) const {return direction * joint / gear_ratio;}
};

struct DriverConfig
{
  std::vector<JointConfig> joints;
  std::string can_interface = "can0";
  Seconds feedback_timeout{0.05};     // older feedback than this is a comms loss
  Seconds start_timeout{0.5};         // wait for the first feedback on activation
  Seconds hold_time{0.05};            // hold torque commanded before the brakes release
  Seconds brake_release_time{0.1};    // mechanical delay, the arm holds still during it
  Seconds brake_engage_time{0.1};     // mechanical delay, the drives stay on during it
  double start_tolerance = 0.035;     // how far outside its limits a joint may start
};

/// Read and check the YAML file. Throws std::runtime_error with the reason.
DriverConfig load_config(const std::string & path);

}  // namespace robot_arm_hardware
