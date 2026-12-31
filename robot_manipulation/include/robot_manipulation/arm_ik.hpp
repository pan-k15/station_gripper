// Closed-form inverse kinematics of the Station Arm: J1 vertical, J2 and J3 parallel, J4-J6 a
// spherical wrist. Zero pose straight up. Metres, radians.
#pragma once

#include <Eigen/Geometry>
#include <array>
#include <vector>

namespace robot_manipulation
{
using Joints = std::array<double, 6>;

struct ArmGeometry
{
  double shoulder;   // base to the axis of J2
  double upper;      // J2 to J3
  double forearm;    // J3 to the wrist centre
  double tool;       // wrist centre to the TCP
  Joints lower, upper_limit;
};

Eigen::Isometry3d forward(const ArmGeometry & arm, const Joints & q);

/// All solutions within the joint limits (full turns of a joint included), nearest to the seed first.
/// Where the wrist is singular (J5 = 0) J4 keeps the value of the seed.
std::vector<Joints> inverse(
  const ArmGeometry & arm, const Eigen::Isometry3d & tcp, const Joints & seed);
}  // namespace robot_manipulation
