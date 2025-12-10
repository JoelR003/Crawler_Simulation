#ifndef FORCE_PLUGIN_HH_
#define FORCE_PLUGIN_HH_

#include <ignition/gazebo/System.hh>
#include <sdf/sdf.hh>
#include <ignition/math/Vector3.hh>
#include <ignition/transport/Node.hh>
#include <ignition/msgs/vector3d.pb.h>
#include <ignition/msgs/boolean.pb.h>

#include <vector>

namespace adhesion_force {

class AdhesionForce : public ignition::gazebo::System,
                   public ignition::gazebo::ISystemConfigure,
                   public ignition::gazebo::ISystemPreUpdate {
 public:
  AdhesionForce();
  ~AdhesionForce() override;

  void Configure(const ignition::gazebo::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 ignition::gazebo::EntityComponentManager &_ecm,
                 ignition::gazebo::EventManager &_eventMgr) override;

  void PreUpdate(const ignition::gazebo::UpdateInfo &_info,
                 ignition::gazebo::EntityComponentManager &_ecm) override;
  private:
  double PrintTotalMass(const ignition::gazebo::EntityComponentManager &_ecm, const std::string &vehicleName);
  double GetAverageFriction(const ignition::gazebo::EntityComponentManager &_ecm, const std::string &vehicleName);
  ignition::gazebo::Entity entitySdf_;
  std::vector<ignition::gazebo::Entity> wheelEntities_;
  double vehicleMass_;
  std::string entity_name_; 
  bool isConfigured_ = false;  
  std::shared_ptr<const sdf::Element> sdf_;  
  ignition::math::Vector3d userForce_{0, 0, 0};     // Force set at runtime
  ignition::math::Vector3d initialForce_{0, 0, 0};  // Original computed force
  bool useUserForce_{false};                        // Flag to switch between forces
  ignition::transport::Node node_;                  // Transport node to listen for messages4
  double lastPitch_ = -900;

  // Message force subscriber callbacks
  void OnForceMsg(const ignition::msgs::Vector3d &_msg);
  void OnResetMsg(const ignition::msgs::Boolean &_msg);

};

}  

#endif
