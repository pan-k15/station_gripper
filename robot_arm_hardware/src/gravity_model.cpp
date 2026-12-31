#include "robot_arm_hardware/gravity_model.hpp"

#include <map>
#include <stdexcept>

#include <kdl_parser/kdl_parser.hpp>

namespace robot_arm_hardware
{

GravityModel::GravityModel(const std::string & urdf, const std::vector<std::string> & joints)
{
  if (!kdl_parser::treeFromString(urdf, tree_)) {
    throw std::runtime_error("the gravity model cannot parse the URDF");
  }
  std::map<std::string, unsigned int> found;
  for (const auto & segment : tree_.getSegments()) {
    const auto & joint = segment.second.segment.getJoint();
    if (joint.getType() != KDL::Joint::Fixed) {
      found[joint.getName()] = segment.second.q_nr;
    }
  }
  for (const auto & name : joints) {
    const auto it = found.find(name);
    if (it == found.end()) {
      throw std::runtime_error("the URDF has no moving joint '" + name + "'");
    }
    index_.push_back(it->second);
  }
  const auto n = tree_.getNrOfJoints();
  q_.resize(n);
  zero_.resize(n);
  torque_.resize(n);
  solver_ = std::make_unique<KDL::TreeIdSolver_RNE>(tree_, KDL::Vector(0.0, 0.0, -9.81));
}

void GravityModel::compute(const std::vector<double> & position, std::vector<double> & torque)
{
  for (std::size_t i = 0; i < index_.size(); ++i) {
    q_(index_[i]) = position[i];
  }
  // cannot fail: all sizes come from the same tree
  solver_->CartToJnt(q_, zero_, zero_, no_load_, torque_);
  for (std::size_t i = 0; i < index_.size(); ++i) {
    torque[i] = torque_(index_[i]);
  }
}

}  // namespace robot_arm_hardware
