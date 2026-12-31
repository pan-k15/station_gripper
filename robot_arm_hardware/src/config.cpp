#include <cmath>
#include <set>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

#include "robot_arm_hardware/types.hpp"

namespace robot_arm_hardware
{
namespace
{

template<typename T>
T get(const YAML::Node & node, const std::string & key, const std::string & where)
{
  if (!node[key]) {
    throw std::runtime_error(where + ": '" + key + "' is missing");
  }
  try {
    return node[key].as<T>();
  } catch (const YAML::Exception &) {
    throw std::runtime_error(where + ": '" + key + "' has the wrong type");
  }
}

void check(bool ok, const std::string & message)
{
  if (!ok) {
    throw std::runtime_error(message);
  }
}

}  // namespace

DriverConfig load_config(const std::string & path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("cannot read '" + path + "': " + e.what());
  }

  DriverConfig c;
  c.can_interface = get<std::string>(root, "can_interface", path);
  c.feedback_timeout = Seconds(get<double>(root, "feedback_timeout", path));
  c.start_timeout = Seconds(get<double>(root, "start_timeout", path));
  c.hold_time = Seconds(get<double>(root, "hold_time", path));
  c.brake_release_time = Seconds(get<double>(root, "brake_release_time", path));
  c.brake_engage_time = Seconds(get<double>(root, "brake_engage_time", path));
  c.start_tolerance = get<double>(root, "start_tolerance", path);
  // written so that NaN fails too
  check(
    c.feedback_timeout.count() > 0.0 && c.feedback_timeout.count() <= 0.05,
    "feedback_timeout must be above 0 and at most 0.05 s");
  check(
    c.start_timeout.count() > 0.0 && c.hold_time.count() > 0.0 &&
    c.brake_release_time.count() >= 0.0 && c.brake_engage_time.count() >= 0.0 &&
    c.start_tolerance >= 0.0, "times and start_tolerance must not be negative");

  std::set<int> ids, outputs;
  const auto joints = root["joints"];
  check(joints && joints.IsMap() && joints.size() > 0, "'joints' is missing or empty");
  for (const auto & item : joints) {
    const auto name = item.first.as<std::string>();
    const auto & n = item.second;
    JointConfig j;
    j.name = name;
    j.can_id = get<int>(n, "can_id", name);
    j.gear_ratio = get<double>(n, "gear_ratio", name);
    j.direction = get<int>(n, "direction", name);
    j.zero_offset = get<double>(n, "zero_offset", name);
    j.lower = get<double>(n, "lower", name);
    j.upper = get<double>(n, "upper", name);
    j.max_velocity = get<double>(n, "max_velocity", name);
    j.max_effort = get<double>(n, "max_effort", name);
    if (n["brake_output"]) {
      j.brake_output = get<int>(n, "brake_output", name);
      check(outputs.insert(*j.brake_output).second, name + ": brake_output is used twice");
    }
    check(j.can_id > 0 && j.can_id <= 0x7FF, name + ": can_id must be 1 to 2047");
    check(ids.insert(j.can_id).second, name + ": can_id is used twice");
    check(j.gear_ratio > 0.0, name + ": gear_ratio must be positive");
    check(j.direction == 1 || j.direction == -1, name + ": direction must be 1 or -1");
    check(std::isfinite(j.zero_offset), name + ": zero_offset must be a number");
    check(j.lower < j.upper, name + ": lower must be below upper");
    check(j.max_velocity > 0.0 && j.max_effort > 0.0, name + ": limits must be positive");
    c.joints.push_back(j);
  }
  return c;
}

}  // namespace robot_arm_hardware
