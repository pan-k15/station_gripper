// Holds one item at the gripper with the same detachable joint that gz::sim::systems::DetachableJoint
// makes. That system is bound to one named model and attaches it on start-up. This one attaches any
// model on request, so items can be spawned at any time and always start detached.
//
//   /vacuum/attach    gz.msgs.StringMsg  name of the model to hold
//   /vacuum/detach    gz.msgs.Empty
//   /vacuum/attached  gz.msgs.StringMsg  name of the model that is held, or empty. Sent at 50 Hz.
#include <mutex>
#include <optional>
#include <string>

#include <gz/msgs/empty.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

namespace robot_simulation
{

class VacuumJoint
  : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    const auto name = sdf->Get<std::string>("parent_link");
    gripper_ = gz::sim::Model(entity).LinkByName(ecm, name);
    if (gripper_ == gz::sim::kNullEntity) {
      gzerr << "VacuumJoint: no link '" << name << "'" << std::endl;
      return;
    }
    node_.Subscribe("/vacuum/attach", &VacuumJoint::OnAttach, this);
    node_.Subscribe("/vacuum/detach", &VacuumJoint::OnDetach, this);
    publisher_ = node_.Advertise<gz::msgs::StringMsg>("/vacuum/attached");
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (info.paused || gripper_ == gz::sim::kNullEntity) {
      return;
    }
    std::optional<std::string> request;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      request.swap(request_);
    }
    const bool gone = joint_ != gz::sim::kNullEntity && !ecm.HasEntity(item_);
    if (joint_ != gz::sim::kNullEntity && (gone || (request && *request != held_))) {
      ecm.RequestRemoveEntity(joint_);
      joint_ = gz::sim::kNullEntity;
      held_.clear();
    }
    if (request && !request->empty() && joint_ == gz::sim::kNullEntity) {
      Attach(*request, ecm);
    }
    if (info.simTime - sent_ >= std::chrono::milliseconds(20) || info.simTime < sent_) {
      sent_ = info.simTime;
      gz::msgs::StringMsg message;
      message.set_data(held_);
      publisher_.Publish(message);
    }
  }

private:
  void Attach(const std::string & name, gz::sim::EntityComponentManager & ecm)
  {
    const auto model = ecm.EntityByComponents(
      gz::sim::components::Model(), gz::sim::components::Name(name));
    const auto links = gz::sim::Model(model).Links(ecm);
    if (model == gz::sim::kNullEntity || links.empty()) {
      gzwarn << "VacuumJoint: no model '" << name << "'" << std::endl;
      return;
    }
    item_ = links.front();
    joint_ = ecm.CreateEntity();
    ecm.CreateComponent(
      joint_, gz::sim::components::DetachableJoint({gripper_, item_, "fixed"}));
    held_ = name;
  }

  void OnAttach(const gz::msgs::StringMsg & message)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    request_ = message.data();
  }

  void OnDetach(const gz::msgs::Empty &)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    request_ = std::string();
  }

  gz::transport::Node node_;
  gz::transport::Node::Publisher publisher_;
  std::mutex mutex_;
  std::optional<std::string> request_;
  std::string held_;
  std::chrono::steady_clock::duration sent_{0};
  gz::sim::Entity gripper_{gz::sim::kNullEntity};
  gz::sim::Entity item_{gz::sim::kNullEntity};
  gz::sim::Entity joint_{gz::sim::kNullEntity};
};

}  // namespace robot_simulation

GZ_ADD_PLUGIN(
  robot_simulation::VacuumJoint, gz::sim::System,
  robot_simulation::VacuumJoint::ISystemConfigure, robot_simulation::VacuumJoint::ISystemPreUpdate)
