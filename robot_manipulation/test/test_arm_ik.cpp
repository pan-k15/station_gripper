#include <gtest/gtest.h>

#include <random>

#include "robot_manipulation/arm_ik.hpp"

using robot_manipulation::ArmGeometry;
using robot_manipulation::forward;
using robot_manipulation::inverse;
using robot_manipulation::Joints;

static const ArmGeometry kArm{0.16, 0.35, 0.35, 0.173,
  {-2.96706, -2.094395, -2.617994, -3.141593, -2.094395, -6.283185},
  {2.96706, 2.094395, 2.617994, 3.141593, 2.094395, 6.283185}};

static double difference(const Joints & a, const Joints & b)
{
  double most = 0;
  for (size_t i = 0; i < 6; ++i) {most = std::max(most, std::abs(a[i] - b[i]));}
  return most;
}

TEST(ArmIk, ZeroPoseIsStraightUp)
{
  const auto tcp = forward(kArm, {});
  EXPECT_NEAR(tcp.translation().z(), 0.16 + 0.35 + 0.35 + 0.173, 1e-12);
  EXPECT_TRUE(tcp.linear().isIdentity(1e-12));
}

TEST(ArmIk, FindsTheJointsAgain)
{
  std::mt19937 random(1);
  for (int k = 0; k < 100000; ++k) {
    Joints q;
    for (size_t i = 0; i < 6; ++i) {
      q[i] = std::uniform_real_distribution<>(kArm.lower[i], kArm.upper_limit[i])(random);
    }
    const auto tcp = forward(kArm, q);
    const auto all = inverse(kArm, tcp, q);
    ASSERT_FALSE(all.empty());
    // near a stretched elbow or a singular wrist, joints are less exact than poses
    if (std::abs(q[2]) > 0.01 && std::abs(q[4]) > 0.01) {
      ASSERT_LT(difference(all.front(), q), 1e-6) << "case " << k;
    }
    for (const auto & s : all) {
      ASSERT_TRUE(forward(kArm, s).isApprox(tcp, 1e-7)) << "case " << k;
      for (size_t i = 0; i < 6; ++i) {
        ASSERT_GE(s[i], kArm.lower[i]);
        ASSERT_LE(s[i], kArm.upper_limit[i]);
      }
    }
  }
}

TEST(ArmIk, SingularWristKeepsJoint4OfTheSeed)
{
  const Joints q{0.3, 0.5, 0.8, 0.7, 0.0, -0.4};
  const auto all = inverse(kArm, forward(kArm, q), q);
  ASSERT_FALSE(all.empty());
  EXPECT_LT(difference(all.front(), q), 1e-6);
}

TEST(ArmIk, ToolDownOffersBothSidesOfTheWrist)
{
  Eigen::Isometry3d tcp = Eigen::Isometry3d::Identity();
  tcp.translation() << 0.5, 0.0, 0.0;
  tcp.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitY()).toRotationMatrix();
  bool straight = false, turned = false;
  for (const auto & q : inverse(kArm, tcp, {})) {
    straight = straight || std::abs(q[3]) < 1e-6;
    turned = turned || std::abs(std::abs(q[3]) - M_PI) < 1e-5;
  }
  EXPECT_TRUE(straight);
  EXPECT_TRUE(turned);
}

TEST(ArmIk, OutOfReachHasNoSolution)
{
  Eigen::Isometry3d tcp = Eigen::Isometry3d::Identity();
  tcp.translation() << 0.9, 0.0, 0.5;
  EXPECT_TRUE(inverse(kArm, tcp, {}).empty());
}
