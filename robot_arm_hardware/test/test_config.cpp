#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "robot_arm_hardware/types.hpp"

using robot_arm_hardware::JointConfig;
using robot_arm_hardware::load_config;

namespace
{

/// Load the real file with one piece of text replaced.
void load_changed(const std::string & from, const std::string & to)
{
  std::ifstream in(ACTUATORS_YAML);
  std::stringstream text;
  text << in.rdbuf();
  auto s = text.str();
  const auto at = s.find(from);
  ASSERT_NE(at, std::string::npos) << from;
  s.replace(at, from.size(), to);
  const auto path = testing::TempDir() + "actuators_changed.yaml";
  std::ofstream(path) << s;
  EXPECT_THROW(load_config(path), std::runtime_error) << from << " -> " << to;
  std::remove(path.c_str());
}

}  // namespace

TEST(Config, LoadsTheInstalledFile)
{
  const auto c = load_config(ACTUATORS_YAML);
  ASSERT_EQ(c.joints.size(), 6u);
  EXPECT_DOUBLE_EQ(c.feedback_timeout.count(), 0.05);
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_EQ(c.joints[i].name, "joint" + std::to_string(i + 1));
    // brakes on J2 and J3 only
    EXPECT_EQ(c.joints[i].brake_output.has_value(), i == 1 || i == 2);
  }
}

TEST(Config, RejectsBadValues)
{
  load_changed("feedback_timeout: 0.05", "feedback_timeout: 0.2");
  load_changed("feedback_timeout: 0.05", "feedback_timeout: .nan");
  load_changed("can_id: 2", "can_id: 1");
  load_changed("brake_output: 1", "brake_output: 0");
  load_changed("direction: 1", "direction: 0");
  load_changed("gear_ratio: 40.0", "gear_ratio: 0.0");
  load_changed("gear_ratio: 40.0", "gear_ratio: many");
  load_changed("lower: -2.967060", "lower: 3.0");
  load_changed("max_effort: 75.0", "other: 1");
  EXPECT_THROW(load_config("/does/not/exist.yaml"), std::runtime_error);
}

TEST(Config, ConvertsBetweenMotorAndJoint)
{
  JointConfig j;
  j.gear_ratio = 50.0;
  j.direction = -1;
  j.zero_offset = 0.1;
  EXPECT_DOUBLE_EQ(j.motor_position(0.3), -20.0);
  EXPECT_NEAR(j.joint_position(j.motor_position(0.3)), 0.3, 1e-12);
  EXPECT_NEAR(j.joint_velocity(j.motor_velocity(0.7)), 0.7, 1e-12);
  EXPECT_DOUBLE_EQ(j.motor_torque(50.0), -1.0);
  // power is the same on both sides of the gear
  EXPECT_NEAR(j.motor_torque(10.0) * j.motor_velocity(0.5), 10.0 * 0.5, 1e-12);
}
