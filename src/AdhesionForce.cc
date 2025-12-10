#include "force/AdhesionForce.hh"
#include <ignition/plugin/Register.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Inertial.hh>
#include <ignition/gazebo/components/ExternalWorldWrenchCmd.hh>
#include <ignition/common/Console.hh>
#include <ignition/math/Vector3.hh>
#include <ignition/math/Quaternion.hh>
#include <ignition/transport/Node.hh>
#include <ignition/msgs/vector3d.pb.h>
#include <ignition/msgs/boolean.pb.h>
#include <vector>
#include <cmath>

namespace adhesion_force {

AdhesionForce::AdhesionForce() {
    ignerr << "AdhesionForce constructor called" << std::endl;
}

AdhesionForce::~AdhesionForce() {
    ignerr << "AdhesionForce destructor called" << std::endl;
}

double AdhesionForce::PrintTotalMass(const ignition::gazebo::EntityComponentManager &_ecm, const std::string &vehicleName) {
    auto entities = _ecm.EntitiesByComponents(ignition::gazebo::components::Name(vehicleName));
    if (entities.empty()) {
        ignerr << "Cannot calculate total mass: Vehicle '" << vehicleName << "' not found in the world!" << std::endl;
        return 0.0;
    }
    ignition::gazebo::Entity vehicleEntity = entities[0];

    double totalMass = 0.0;
    _ecm.Each<ignition::gazebo::components::Link, ignition::gazebo::components::Inertial>(
        [&](const ignition::gazebo::Entity &entity,
            const ignition::gazebo::components::Link *,
            const ignition::gazebo::components::Inertial *inertial) -> bool {
            ignition::gazebo::Entity parent = entity;
            while (parent != ignition::gazebo::kNullEntity && parent != vehicleEntity) {
                parent = _ecm.ParentEntity(parent);
            }
            if (parent == vehicleEntity) {
                double mass = inertial->Data().MassMatrix().Mass();
                totalMass += mass;
                auto nameComp = _ecm.Component<ignition::gazebo::components::Name>(entity);
                std::string linkName = nameComp ? nameComp->Data() : "Unnamed";
                ignmsg << "Link: " << linkName << " (ID: " << entity << "), Mass: " << mass << " kg" << std::endl;
            }
            return true;
        });

    ignmsg << "Total mass of " << vehicleName << " (ID: " << vehicleEntity << "): " << totalMass << " kg" << std::endl;
    return totalMass;
}

void PrintEntityComponents(const ignition::gazebo::Entity &_entity,
                           const ignition::gazebo::EntityComponentManager &_ecm) {
    ignmsg << "=== Components for entity [" << _entity << "] ===" << std::endl;
    auto componentTypeIds = _ecm.ComponentTypes(_entity);
    for (const auto &typeId : componentTypeIds) {
        ignmsg << "- Component ID: " << typeId << std::endl;
    }
}
void AdhesionForce::OnForceMsg(const ignition::msgs::Vector3d &_msg) {
    this->userForce_.Set(_msg.x(), _msg.y(), _msg.z());
    this->useUserForce_ = true;
    ignmsg << "[AdhesionForce] Received custom force: " << this->userForce_ << std::endl;
}

void AdhesionForce::OnResetMsg(const ignition::msgs::Boolean &_msg) {
    if (_msg.data()) {
        this->useUserForce_ = false;
        ignmsg << "[AdhesionForce] Reset to initial force" << std::endl;
    }
}

void AdhesionForce::Configure(const ignition::gazebo::Entity &,
                            const std::shared_ptr<const sdf::Element> &_sdf,
                            ignition::gazebo::EntityComponentManager &,
                            ignition::gazebo::EventManager &) {
    ignmsg << "Entering AdhesionForce::Configure" << std::endl;
    ignmsg << "Configuration deferred to PreUpdate" << std::endl;
    if (_sdf->HasElement("entity_name"))
    {
        this->entity_name_ = _sdf->Get<std::string>("entity_name");
    }
    else
    {
        ignwarn << "No <entity_name> specified in SDF";
    }
    this->node_.Subscribe( "/" + this->entity_name_ + "/adhesion_force", &AdhesionForce::OnForceMsg, this);
    this->node_.Subscribe( "/" + this->entity_name_ + "/reset_force", &AdhesionForce::OnResetMsg, this);
}

void AdhesionForce::PreUpdate(const ignition::gazebo::UpdateInfo &_info,
                            ignition::gazebo::EntityComponentManager &_ecm) {
    if (_info.paused) return;

    if (!this->isConfigured_) {
        this->vehicleMass_ = this->PrintTotalMass(_ecm, entity_name_);

        auto entities = _ecm.EntitiesByComponents(ignition::gazebo::components::Name(entity_name_));
        if (entities.empty()) {
            ignerr << "ROSbot XL not found in the world!" << std::endl;
            this->isConfigured_ = true;
            return;
        }
        this->entitySdf_ = entities[0];

        auto entityNameComp = _ecm.Component<ignition::gazebo::components::Name>(this->entitySdf_);
        ignmsg << "Found Entity ID: " << this->entitySdf_
               << ", Name: " << (entityNameComp ? entityNameComp->Data() : "Unnamed") << std::endl;
        PrintEntityComponents(this->entitySdf_, _ecm);

        ignmsg << "Searching for wheel links..." << std::endl;
        _ecm.Each<ignition::gazebo::components::Link, ignition::gazebo::components::Name>(
            [&](const ignition::gazebo::Entity &entity,
                const ignition::gazebo::components::Link *,
                const ignition::gazebo::components::Name *name) -> bool {
                if (name->Data() == "fl_wheel_link" || name->Data() == "fr_wheel_link" ||
                    name->Data() == "rl_wheel_link" || name->Data() == "rr_wheel_link") {
                    this->wheelEntities_.push_back(entity);
                    ignmsg << "Found wheel: " << name->Data() << " (ID: " << entity << ")" << std::endl;
                }
                return true;
            });

        this->isConfigured_ = true;
    }

    if (this->wheelEntities_.empty()) {
        ignwarn << "No wheels found to apply force!" << std::endl;
        return;
    }
    // Get the robot pose and orientation
    auto poseComp = _ecm.Component<ignition::gazebo::components::Pose>(this->entitySdf_);
    if (!poseComp) {
        ignwarn << "No pose component found for vehicle!" << std::endl;
        return;
    }
    //Extract orientation in quaternions
    ignition::math::Pose3d pose = poseComp->Data();
    ignition::math::Quaterniond orientation = pose.Rot();
    
    // direction perp to the surface
    ignition::math::Vector3d normal = orientation.RotateVector(ignition::math::Vector3d(0, 0, 1));
    normal.Normalize();
    // prev orientation in degrees for debugging
    double pitchDeg = orientation.Euler().Y() * 180.0 / M_PI;
    
    // gravity vector 
    const double g = 9.81;
    ignition::math::Vector3d gravity(0, 0, -g);
    
    // Compute cos(θ) and sin(θ)
    double cosTheta = std::abs(normal.Z()); // cos(θ) = |n_z|
    double sinTheta = std::sqrt(1.0 - cosTheta * cosTheta); // sin(θ) = sqrt(1 - cos^2(θ))

//  tangential direction (down the ramp)
   ignition::math::Vector3d tangentialGravity = gravity * this->vehicleMass_ - (gravity.Dot(normal) * this->vehicleMass_) * normal;
   ignition::math::Vector3d tangentialDirection = tangentialGravity.Normalized();

   // Compute forces
   ignition::math::Vector3d normalForce = -normal * (this->vehicleMass_ * g * cosTheta); 
   ignition::math::Vector3d tangentialGravityCorrected = tangentialDirection * (this->vehicleMass_ * g * sinTheta);
   
   // perp to the inclination:
double adhesionMagnitude = this->vehicleMass_ * g * 0.6; 
ignition::math::Vector3d adhesionForce = -normal * adhesionMagnitude;


    ignition::math::Vector3d compensationForce = 1 * -tangentialGravityCorrected + adhesionForce;
   

    if (!this->useUserForce_) {
        this->initialForce_ = compensationForce;
}
    ignition::math::Vector3d chosenForce = this->useUserForce_ ? this->userForce_ : compensationForce;
    
     if (std::abs(pitchDeg - lastPitch_) > 0.5) {
    
       // Logging forces+pitch for debugging
        if (compensationForce.Length() < 1e-3) {
        ignmsg << "Flat surface or negligible slope: no compensation force needed" << std::endl;
        return;
        }else{   
        ignmsg << "Robot pitch changed to: " << pitchDeg << " degrees" << std::endl;
        lastPitch_ = pitchDeg;
        ignmsg << "Normal force: " << normalForce << std::endl;
        ignmsg << "Tangential gravity: " << tangentialGravityCorrected << std::endl;
        ignmsg << "Applying perpendicular (normal) force: " << adhesionForce << std::endl;

        ignmsg << "Compensation force: " << chosenForce << std::endl;
        }
    }
    ignition::math::Vector3d forcePerWheel = chosenForce / this->wheelEntities_.size();


for (const auto &wheel : this->wheelEntities_) {
    // Get wheel pose to compute relative position vector r
    auto wheelPoseComp = _ecm.Component<ignition::gazebo::components::Pose>(wheel);
    if (!wheelPoseComp) {
        ignwarn << "Wheel pose not found, skipping torque calculation" << std::endl;
        continue;
    }

    ignition::math::Vector3d wheelPos = wheelPoseComp->Data().Pos();
    ignition::math::Vector3d vehiclePos = pose.Pos();
    ignition::math::Vector3d r = wheelPos;

    // Torque = r × F
    ignition::math::Vector3d torque = r.Cross(forcePerWheel);

    auto wrenchComp = _ecm.Component<ignition::gazebo::components::ExternalWorldWrenchCmd>(wheel);
    if (!wrenchComp) {
        ignition::msgs::Wrench defaultWrench;
        _ecm.CreateComponent(wheel, ignition::gazebo::components::ExternalWorldWrenchCmd(defaultWrench));
        wrenchComp = _ecm.Component<ignition::gazebo::components::ExternalWorldWrenchCmd>(wheel);
    }

    if (wrenchComp) {
        ignition::msgs::Vector3d msgForce;
        msgForce.set_x(forcePerWheel.X());
        msgForce.set_y(forcePerWheel.Y());
        msgForce.set_z(forcePerWheel.Z());

        ignition::msgs::Vector3d msgTorque;
        msgTorque.set_x(torque.X());
        msgTorque.set_y(torque.Y());
        msgTorque.set_z(torque.Z());

        wrenchComp->Data().set_allocated_force(new ignition::msgs::Vector3d(msgForce));
        wrenchComp->Data().set_allocated_torque(new ignition::msgs::Vector3d(msgTorque));
    }
    if (std::abs(pitchDeg - lastPitch_) > 0.5) {
        ignmsg << "Applied force: " << forcePerWheel << ", torque: " << torque << " at wheel " << wheel << std::endl;
        std::cout << "Force applied to wheel [" << wheel << "]: "
          << "Fx: " << forcePerWheel.X() << ", "
          << "Fy: " << forcePerWheel.Y() << ", "
          << "Fz: " << forcePerWheel.Z() << std::endl;

        std::cout << "Torque applied to wheel [" << wheel << "]: "
          << "Tx: " << torque.X() << ", "
          << "Ty: " << torque.Y() << ", "
          << "Tz: " << torque.Z() << std::endl;
    }
}

}
}  

IGNITION_ADD_PLUGIN(
    adhesion_force::AdhesionForce,
    ignition::gazebo::System,
    adhesion_force::AdhesionForce::ISystemConfigure,
    adhesion_force::AdhesionForce::ISystemPreUpdate
)
