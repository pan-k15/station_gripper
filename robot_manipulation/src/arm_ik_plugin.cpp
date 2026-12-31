// MoveIt kinematics plugin around the closed-form solver. The link lengths come from the robot model.
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include "robot_manipulation/arm_ik.hpp"

namespace robot_manipulation
{
class ArmIkPlugin : public kinematics::KinematicsBase
{
  using Pose = geometry_msgs::msg::Pose;
  using ErrorCode = moveit_msgs::msg::MoveItErrorCodes;
  using Options = kinematics::KinematicsQueryOptions;

public:
  bool initialize(
    const rclcpp::Node::SharedPtr & node, const moveit::core::RobotModel & model,
    const std::string & group, const std::string & base, const std::vector<std::string> & tips,
    double discretization) override
  {
    node_ = node;
    storeValues(model, group, base, tips, discretization);
    const auto logger = node->get_logger().get_child("arm_ik");
    const auto * jmg = model.getJointModelGroup(group);
    if (!jmg || jmg->getActiveJointModels().size() != 6 || tips.size() != 1) {
      RCLCPP_ERROR(logger, "group '%s' needs six joints and one tip", group.c_str());
      return false;
    }
    names_ = jmg->getActiveJointModelNames();
    links_ = {tips[0]};

    moveit::core::RobotState state(robot_model_);
    state.setToDefaultValues();
    state.setJointGroupPositions(jmg, std::vector<double>(6, 0.0));
    state.update();
    const auto to_base = state.getGlobalLinkTransform(base).inverse();
    const auto height = [&](size_t joint) {
        const auto * link = jmg->getActiveJointModels()[joint]->getChildLinkModel();
        return (to_base * state.getGlobalLinkTransform(link)).translation().z();
      };
    arm_.shoulder = height(1);
    arm_.upper = height(2) - height(1);
    arm_.forearm = height(4) - height(2);
    arm_.tool = (to_base * state.getGlobalLinkTransform(tips[0])).translation().z() - height(4);
    for (size_t i = 0; i < 6; ++i) {
      const auto & b = jmg->getActiveJointModels()[i]->getVariableBounds()[0];
      arm_.lower[i] = b.min_position_;
      arm_.upper_limit[i] = b.max_position_;
    }

    // The solver is only right for this kind of arm, so compare it with the model.
    for (int k = 0; k < 20; ++k) {
      state.setToRandomPositions(jmg);
      state.update();
      std::vector<double> q;
      state.copyJointGroupPositions(jmg, q);
      const auto model_tcp = state.getGlobalLinkTransform(base).inverse() *
        state.getGlobalLinkTransform(tips[0]);
      if (!forward(arm_, joints(q)).isApprox(model_tcp, 1e-6)) {
        RCLCPP_ERROR(logger, "the robot model is not an arm that this solver knows");
        return false;
      }
    }
    return true;
  }

  bool getPositionIK(
    const Pose & pose, const std::vector<double> & seed, std::vector<double> & solution,
    ErrorCode & error, const Options & options) const override
  {
    return searchPositionIK(pose, seed, 0, {}, solution, IKCallbackFn(), error, options);
  }

  bool getPositionIK(
    const std::vector<Pose> & poses, const std::vector<double> & seed,
    std::vector<std::vector<double>> & solutions, kinematics::KinematicsResult & result,
    const Options &) const override
  {
    solutions.clear();
    if (poses.size() != 1 || seed.size() != 6) {
      result.kinematic_error = poses.empty() ? kinematics::KinematicErrors::EMPTY_TIP_POSES :
        kinematics::KinematicErrors::MULTIPLE_TIPS_NOT_SUPPORTED;
      return false;
    }
    for (const auto & q : solve(poses[0], seed)) {solutions.emplace_back(q.begin(), q.end());}
    result.kinematic_error = solutions.empty() ? kinematics::KinematicErrors::NO_SOLUTION :
      kinematics::KinematicErrors::OK;
    result.solution_percentage = solutions.empty() ? 0.0 : 1.0;
    return !solutions.empty();
  }

  bool searchPositionIK(
    const Pose & pose, const std::vector<double> & seed, double timeout,
    std::vector<double> & solution, ErrorCode & error, const Options & options) const override
  {
    return searchPositionIK(pose, seed, timeout, {}, solution, IKCallbackFn(), error, options);
  }

  bool searchPositionIK(
    const Pose & pose, const std::vector<double> & seed, double timeout,
    const std::vector<double> & consistency, std::vector<double> & solution, ErrorCode & error,
    const Options & options) const override
  {
    return searchPositionIK(
      pose, seed, timeout, consistency, solution, IKCallbackFn(), error, options);
  }

  bool searchPositionIK(
    const Pose & pose, const std::vector<double> & seed, double timeout,
    std::vector<double> & solution, const IKCallbackFn & callback, ErrorCode & error,
    const Options & options) const override
  {
    return searchPositionIK(pose, seed, timeout, {}, solution, callback, error, options);
  }

  // There are only finitely many solutions, so the timeout plays no part.
  bool searchPositionIK(
    const Pose & pose, const std::vector<double> & seed, double,
    const std::vector<double> & consistency, std::vector<double> & solution,
    const IKCallbackFn & callback, ErrorCode & error, const Options &) const override
  {
    error.val = ErrorCode::NO_IK_SOLUTION;
    if (seed.size() != 6) {return false;}
    for (const auto & q : solve(pose, seed)) {
      bool near = true;
      for (size_t i = 0; i < consistency.size() && i < 6; ++i) {
        near = near && std::abs(q[i] - seed[i]) <= consistency[i];
      }
      if (!near) {continue;}
      solution.assign(q.begin(), q.end());
      error.val = ErrorCode::SUCCESS;
      if (callback) {callback(pose, solution, error);}
      if (error.val == ErrorCode::SUCCESS) {return true;}
    }
    return false;
  }

  bool getPositionFK(
    const std::vector<std::string> & links, const std::vector<double> & q,
    std::vector<Pose> & poses) const override
  {
    if (links != links_ || q.size() != 6) {return false;}
    poses = {tf2::toMsg(forward(arm_, joints(q)))};
    return true;
  }

  const std::vector<std::string> & getJointNames() const override {return names_;}
  const std::vector<std::string> & getLinkNames() const override {return links_;}

private:
  static Joints joints(const std::vector<double> & q)
  {
    Joints out;
    std::copy_n(q.begin(), 6, out.begin());
    return out;
  }

  std::vector<Joints> solve(const Pose & pose, const std::vector<double> & seed) const
  {
    Eigen::Isometry3d tcp;
    tf2::fromMsg(pose, tcp);
    return inverse(arm_, tcp, joints(seed));
  }

  ArmGeometry arm_{};
  std::vector<std::string> names_, links_;
};
}  // namespace robot_manipulation

PLUGINLIB_EXPORT_CLASS(robot_manipulation::ArmIkPlugin, kinematics::KinematicsBase)
