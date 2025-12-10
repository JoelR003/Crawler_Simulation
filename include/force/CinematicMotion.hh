#ifndef CINEMATIC_MOTION_HH
#define CINEMATIC_MOTION_HH

#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Entity.hh>
#include <sdf/Element.hh>
#include <ignition/gazebo/components/LinearVelocity.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>

namespace cinematic_motion
{

/// \brief Plugin para aplicar movimiento cinemático constante a un modelo.
///        Se especifican las velocidades vx y vy en el mundo.
class CinematicMotion : public ignition::gazebo::System,
    public ignition::gazebo::ISystemConfigure,
    public ignition::gazebo::ISystemPreUpdate {
public:
  /// \brief Configura el plugin leyendo parámetros del SDF.
  void Configure(const ignition::gazebo::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 ignition::gazebo::EntityComponentManager &ecm,
                 ignition::gazebo::EventManager &eventMgr) override;

  /// \brief Se llama en cada iteración antes de la actualización de la física.
  void PreUpdate(const ignition::gazebo::UpdateInfo &info,
                 ignition::gazebo::EntityComponentManager &ecm) override;

private:
  /// \brief Nombre del modelo objetivo.
  std::string model;

  /// \brief Velocidad constante en el eje X (m/s).
  double vx = 0.0;

  /// \brief Velocidad constante en el eje Y (m/s).
  double vy = 0.0;
  
  bool configured{false};

  /// \brief Entidad objetivo (el modelo al que se le aplica movimiento).
  ignition::gazebo::Entity targetEntity = ignition::gazebo::kNullEntity;
};

}  // namespace cinematic_motion

#endif  // CINEMATIC_MOTION_HH

