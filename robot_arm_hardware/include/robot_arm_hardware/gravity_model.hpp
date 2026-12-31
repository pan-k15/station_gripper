#pragma once

#include <memory>
#include <string>
#include <vector>

#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl/treeidsolver_recursive_newton_euler.hpp>

namespace robot_arm_hardware
{

/// Joint torques that hold the arm still, from the inertials of the whole URDF tree.
/// The root link must stand upright. A gripped item is not included.
class GravityModel
{
public:
  /// Throws std::runtime_error when the URDF does not parse or lacks a joint.
  GravityModel(const std::string & urdf, const std::vector<std::string> & joints);
  GravityModel(const GravityModel &) = delete;
  GravityModel & operator=(const GravityModel &) = delete;

  void compute(const std::vector<double> & position, std::vector<double> & torque);

private:
  KDL::Tree tree_;                    // the solver keeps a reference to it
  std::vector<unsigned int> index_;
  KDL::JntArray q_, zero_, torque_;
  KDL::WrenchMap no_load_;
  std::unique_ptr<KDL::TreeIdSolver_RNE> solver_;
};

}  // namespace robot_arm_hardware
