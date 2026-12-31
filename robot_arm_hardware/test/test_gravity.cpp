#include <gtest/gtest.h>

#include <fstream>
#include <random>
#include <sstream>
#include <vector>

#include <kdl/treefksolverpos_recursive.hpp>
#include <kdl_parser/kdl_parser.hpp>

#include "robot_arm_hardware/gravity_model.hpp"

using robot_arm_hardware::GravityModel;

namespace
{
std::string arm_urdf()
{
  std::ifstream in(ARM_URDF);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}
const std::vector<std::string> kJoints{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
}  // namespace

TEST(Gravity, MatchesTheCadReport)
{
  GravityModel model(arm_urdf(), kJoints);
  std::vector<double> q(6, 0.0), t(6);
  q[1] = M_PI_2;                      // straight out along +X, no item
  model.compute(q, t);
  EXPECT_NEAR(t[0], 0.0, 1e-9);
  EXPECT_NEAR(t[1], -38.8, 0.1);      // the CAD report gives the size, holding up is negative
  EXPECT_NEAR(t[2], -13.3, 0.1);
  EXPECT_NEAR(t[4], -1.8, 0.1);
}

TEST(Gravity, IsTheSlopeOfThePotentialEnergy)
{
  GravityModel model(arm_urdf(), kJoints);
  KDL::Tree tree;
  ASSERT_TRUE(kdl_parser::treeFromString(arm_urdf(), tree));
  KDL::TreeFkSolverPos_recursive fk(tree);
  const auto energy = [&](const std::vector<double> & q) {
      KDL::JntArray jnt(6);
      for (const auto & s : tree.getSegments()) {
        const auto name = s.second.segment.getJoint().getName();
        for (std::size_t i = 0; i < 6; ++i) {
          if (name == kJoints[i]) {jnt(s.second.q_nr) = q[i];}
        }
      }
      double u = 0.0;
      for (const auto & s : tree.getSegments()) {
        KDL::Frame frame;
        fk.JntToCart(jnt, frame, s.first);
        const auto & inertia = s.second.segment.getInertia();
        u += 9.81 * inertia.getMass() * (frame * inertia.getCOG()).z();
      }
      return u;
    };
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> angle(-2.0, 2.0);
  for (int n = 0; n < 50; ++n) {
    std::vector<double> q(6), t(6);
    for (auto & v : q) {v = angle(rng);}
    model.compute(q, t);
    for (std::size_t i = 0; i < 6; ++i) {
      auto a = q, b = q;
      a[i] -= 1e-5;
      b[i] += 1e-5;
      EXPECT_NEAR(t[i], (energy(b) - energy(a)) / 2e-5, 1e-5) << "joint" << i + 1;
    }
  }
}

TEST(Gravity, RejectsBadInput)
{
  EXPECT_THROW(GravityModel("<robot/>", kJoints), std::runtime_error);
  EXPECT_THROW(GravityModel(arm_urdf(), {"joint9"}), std::runtime_error);
}
