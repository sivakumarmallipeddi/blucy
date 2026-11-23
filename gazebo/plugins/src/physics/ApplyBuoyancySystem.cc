#include "ApplyBuoyancySystem.hh"
#include "ModelCenterOfMass.hh"

#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/common/Console.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/plugin/Register.hh>

using namespace blucy_plugins;
using namespace ignition;
using namespace gazebo;

//////////////////////////////////////////////////
void ApplyBuoyancySystem::Configure(const Entity &entity,
                                    const std::shared_ptr<const sdf::Element> &sdf,
                                    EntityComponentManager &ecm,
                                    EventManager &)
{
  this->modelEntity_ = entity;

  // === Read SDF parameters ===
  if (sdf->HasElement("model_name"))
  {
    this->modelName_ = sdf->Get<std::string>("model_name");
  }
  else
  {
    ignwarn << "[ApplyBuoyancySystem] <model_name> not specified. Using default model entity.\n";
  }

  if (sdf->HasElement("link_name"))
  {
    this->linkName_ = sdf->Get<std::string>("link_name");
  }
  else
  {
    ignerr << "[ApplyBuoyancySystem] <link_name> must be specified in plugin.\n";
    return;
  }

  if (!sdf->HasElement("force"))
  {
    ignerr << "[ApplyBuoyancySystem] <force> must be specified in world coordinates.\n";
    return;
  }
  this->worldForce_ = sdf->Get<ignition::math::Vector3d>("force");

  math::Vector3d buoyancyOffset = math::Vector3d::Zero;
  if (sdf->HasElement("center_of_buoyancy"))
    buoyancyOffset = sdf->Get<math::Vector3d>("center_of_buoyancy");

  // === Find link entity ===
  Model model(this->modelEntity_);
  this->linkEntity_ = model.LinkByName(ecm, this->linkName_);

  if (this->linkEntity_ == kNullEntity)
  {
    ignwarn << "[ApplyBuoyancySystem] Link [" << this->linkName_
            << "] not found in model [" << this->modelName_ << "]\n";
    return;
  }

  double totalMass;
  math::Vector3d centerInLink;
  if (!ModelCenterOfMass(this->modelEntity_, this->linkEntity_, ecm,
                         centerInLink, totalMass))
  {
    this->linkEntity_ = kNullEntity;
    return;
  }

  // Keep the nominal buoyancy point fixed to the hull as joints move.
  this->localPoint_ = centerInLink + buoyancyOffset;

  // === Configuration summary ===
  ignmsg << "[ApplyBuoyancySystem] Configured successfully:\n"
         << "  Model: " << (this->modelName_.empty() ? "<unknown>" : this->modelName_) << "\n"
         << "  Link: " << this->linkName_ << "\n"
         << "  World Force: " << this->worldForce_ << " [N]\n"
         << "  Vehicle mass: " << totalMass << " [kg]\n"
         << "  Center of Buoyancy offset from nominal vehicle center of mass: "
         << buoyancyOffset << " [m]\n";
}

//////////////////////////////////////////////////
void ApplyBuoyancySystem::PreUpdate(const UpdateInfo &info,
                                    EntityComponentManager &ecm)
{
  // Skip if simulation is paused or link invalid
  if (info.paused || this->linkEntity_ == kNullEntity)
    return;

  Link link(this->linkEntity_);
  if (!link.Valid(ecm))
    return;

  if (!ecm.Component<components::Pose>(this->linkEntity_))
    return;

  const auto linkPose = ignition::gazebo::worldPose(this->linkEntity_, ecm);
  const auto offsetWorld = linkPose.Rot().RotateVector(this->localPoint_);
  link.AddWorldWrench(ecm, this->worldForce_, offsetWorld.Cross(this->worldForce_));
}

//////////////////////////////////////////////////
// === Plugin registration ===
IGNITION_ADD_PLUGIN(
  blucy_plugins::ApplyBuoyancySystem,
  ignition::gazebo::System,
  blucy_plugins::ApplyBuoyancySystem::ISystemConfigure,
  blucy_plugins::ApplyBuoyancySystem::ISystemPreUpdate)
