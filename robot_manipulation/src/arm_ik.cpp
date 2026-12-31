#include "robot_manipulation/arm_ik.hpp"

#include <algorithm>
#include <cmath>

namespace robot_manipulation
{
namespace
{
constexpr double kLimitTolerance = 1e-6;
constexpr double kSingular = 1e-7;

double distance(const Joints & a, const Joints & b)
{
  double sum = 0;
  for (size_t i = 0; i < 6; ++i) {sum += (a[i] - b[i]) * (a[i] - b[i]);}
  return sum;
}

/// The values of an angle, full turns apart, that lie within the limits.
std::vector<double> turns(double angle, double lower, double upper)
{
  std::vector<double> out;
  const double first = angle + 2 * M_PI * std::ceil((lower - kLimitTolerance - angle) / (2 * M_PI));
  for (double a = first; a <= upper + kLimitTolerance; a += 2 * M_PI) {
    out.push_back(std::clamp(a, lower, upper));
  }
  return out;
}
}  // namespace

Eigen::Isometry3d forward(const ArmGeometry & arm, const Joints & q)
{
  using Eigen::AngleAxisd;
  using Eigen::Translation3d;
  using Eigen::Vector3d;
  return AngleAxisd(q[0], Vector3d::UnitZ()) * Translation3d(0, 0, arm.shoulder) *
         AngleAxisd(q[1], Vector3d::UnitY()) * Translation3d(0, 0, arm.upper) *
         AngleAxisd(q[2], Vector3d::UnitY()) * Translation3d(0, 0, arm.forearm) *
         AngleAxisd(q[3], Vector3d::UnitZ()) * AngleAxisd(q[4], Vector3d::UnitY()) *
         AngleAxisd(q[5], Vector3d::UnitZ()) * Translation3d(0, 0, arm.tool);
}

std::vector<Joints> inverse(
  const ArmGeometry & arm, const Eigen::Isometry3d & tcp, const Joints & seed)
{
  std::vector<Joints> found;
  const Eigen::Matrix3d rotation = tcp.linear();
  const Eigen::Vector3d wrist = tcp.translation() - arm.tool * rotation.col(2);
  const double height = wrist.z() - arm.shoulder;
  const double radius = std::hypot(wrist.x(), wrist.y());
  // above the base every J1 reaches the point
  const double heading = radius > kSingular ? std::atan2(wrist.y(), wrist.x()) : seed[0];

  double cos3 = (radius * radius + height * height - arm.upper * arm.upper -
    arm.forearm * arm.forearm) / (2 * arm.upper * arm.forearm);
  if (std::abs(cos3) > 1 + 1e-9) {return found;}
  cos3 = std::clamp(cos3, -1.0, 1.0);

  for (const bool behind : {false, true}) {
    const double q1 = heading + (behind ? M_PI : 0);
    const double r = behind ? -radius : radius;
    for (const double sign : {1.0, -1.0}) {
      const double q3 = sign * std::acos(cos3);
      const double q2 = std::atan2(r, height) -
        std::atan2(arm.forearm * std::sin(q3), arm.upper + arm.forearm * std::cos(q3));
      const Eigen::Matrix3d m = (Eigen::AngleAxisd(q1, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(q2 + q3, Eigen::Vector3d::UnitY())).toRotationMatrix().transpose() *
        rotation;
      const double sin5 = std::hypot(m(0, 2), m(1, 2));
      for (const double flip : {1.0, -1.0}) {
        double q4, q6;
        const double q5 = std::atan2(flip * sin5, m(2, 2));
        if (sin5 > kSingular) {
          q4 = std::atan2(flip * m(1, 2), flip * m(0, 2));
          q6 = std::atan2(flip * m(2, 1), -flip * m(2, 0));
        } else {
          q4 = seed[3];
          const Eigen::Matrix3d rest = (Eigen::AngleAxisd(q4, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(q5, Eigen::Vector3d::UnitY())).toRotationMatrix().transpose() * m;
          q6 = std::atan2(rest(1, 0), rest(0, 0));
        }
        const Joints q{q1, q2, q3, q4, q5, q6};
        std::array<std::vector<double>, 6> t;
        for (size_t i = 0; i < 6; ++i) {t[i] = turns(q[i], arm.lower[i], arm.upper_limit[i]);}
        for (double a : t[0]) {
          for (double b : t[1]) {
            for (double c : t[2]) {
              for (double d : t[3]) {
                for (double e : t[4]) {
                  for (double f : t[5]) {found.push_back({a, b, c, d, e, f});}
                }
              }
            }
          }
        }
      }
    }
  }
  std::sort(
    found.begin(), found.end(), [&](const Joints & a, const Joints & b) {
      return distance(a, seed) < distance(b, seed);
    });
  return found;
}
}  // namespace robot_manipulation
