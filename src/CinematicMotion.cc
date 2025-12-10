#include "force/CinematicMotion.hh"

#include <ignition/plugin/Register.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/common/Console.hh>
#include <ignition/math/Vector3.hh>
#include <ignition/gazebo/EntityComponentManager.hh>


namespace cinematic_motion {

void CinematicMotion::Configure(
    const ignition::gazebo::Entity &,
    const std::shared_ptr<const sdf::Element> &sdf,
    ignition::gazebo::EntityComponentManager &,
    ignition::gazebo::EventManager &)
{
  if (sdf->HasElement("model"))
    this->model = sdf->Get<std::string>("model");
  else {
    ignerr << "[CinematicMotion] <model> is needed.\n";
    return;
  }

  if (sdf->HasElement("vx"))
    this->vx = sdf->Get<double>("vx");

  if (sdf->HasElement("vy"))
    this->vy = sdf->Get<double>("vy");

  this->configured = false; 
  }

void CinematicMotion::PreUpdate(
    const ignition::gazebo::UpdateInfo &info,
    ignition::gazebo::EntityComponentManager &ecm)
{
  if (!this->configured) {
    bool found = false;

    ecm.Each<ignition::gazebo::components::Name, ignition::gazebo::components::Model>(
      [&](const ignition::gazebo::Entity &ent,
          const ignition::gazebo::components::Name *nameComp,
          const ignition::gazebo::components::Model *) -> bool
      {
        if (nameComp->Data() == this->model)
        {
          this->targetEntity = ent;
          found = true;
          ignmsg << "[CinematicMotion] Model '" << this->model << "' not found.\n";
          return false;
        }
        return true;
      });

    if (!found) {
      // Retry
      return;
    }

    this->configured = true;
    ignmsg << "[CinematicMotion] APplying cinematic movement to '" << this->model
           << "' with vx=" << this->vx << ", vy=" << this->vy << "\n";
  }

  if (this->targetEntity == ignition::gazebo::kNullEntity)
    return;

  auto poseComp = ecm.Component<ignition::gazebo::components::Pose>(this->targetEntity);
  if (!poseComp){
    ignwarn << "[CinematicMotion] Pose not found.\n";
    return;
    }

  double dt = std::chrono::duration<double>(info.dt).count();
  auto pose = poseComp->Data();
  ignition::math::Vector3d oldPos = pose.Pos();
  ignition::math::Vector3d newPos = pose.Pos() + ignition::math::Vector3d(vx * dt, vy * dt, 0.0);
  ignition::math::Pose3d newPose(newPos, pose.Rot());
  ignmsg << "[CinematicMotion] Previous pose: " << oldPos
         << " | New pose: " << newPos << "\n";
  ecm.SetComponentData<ignition::gazebo::components::Pose>(this->targetEntity, newPose);
  ecm.SetChanged(this->targetEntity,
               ignition::gazebo::components::Pose::typeId,
           ignition::gazebo::ComponentState::OneTimeChange);

}

}  

IGNITION_ADD_PLUGIN(cinematic_motion::CinematicMotion,
                    ignition::gazebo::System,
                    ignition::gazebo::ISystemConfigure,
                    ignition::gazebo::ISystemPreUpdate)

