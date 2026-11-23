#pragma once

#include <ignition/common/Console.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Inertial.hh>
#include <ignition/gazebo/components/Pose.hh>

#include <cmath>
#include <vector>

namespace blucy_plugins
{
  // Returns the nominal vehicle center of mass in the selected link frame.
  inline bool ModelCenterOfMass(
      ignition::gazebo::Entity modelEntity, ignition::gazebo::Entity linkEntity,
      const ignition::gazebo::EntityComponentManager &ecm,
      ignition::math::Vector3d &centerInLink, double &totalMass)
  {
    using namespace ignition;
    using namespace gazebo;
    totalMass = 0.0;
    math::Vector3d weightedCenter = math::Vector3d::Zero;
    std::vector<Entity> models{modelEntity};
    while (!models.empty())
    {
      Model model(models.back());
      models.pop_back();
      const auto nestedModels = model.Models(ecm);
      models.insert(models.end(), nestedModels.begin(), nestedModels.end());
      for (const auto entity : model.Links(ecm))
      {
        const auto inertial = ecm.Component<components::Inertial>(entity);
        const auto pose = ecm.Component<components::Pose>(entity);
        if (!inertial || !pose)
        {
          ignerr << "[ModelCenterOfMass] Link [" << entity
                 << "] is missing its inertial or pose component.\n";
          return false;
        }
        const double mass = inertial->Data().MassMatrix().Mass();
        const auto center = (worldPose(entity, ecm) * inertial->Data().Pose()).Pos();
        if (!std::isfinite(mass) || mass < 0 || !center.IsFinite())
        {
          ignerr << "[ModelCenterOfMass] Link [" << entity
                 << "] has an invalid mass or center of mass.\n";
          return false;
        }
        totalMass += mass;
        weightedCenter += mass * center;
      }
    }
    if (!std::isfinite(totalMass) || totalMass <= 0 || !weightedCenter.IsFinite())
    {
      ignerr << "[ModelCenterOfMass] Vehicle has no valid total mass.\n";
      return false;
    }
    const auto linkPose = worldPose(linkEntity, ecm);
    centerInLink = linkPose.Rot().RotateVectorReverse(
        weightedCenter / totalMass - linkPose.Pos());
    return true;
  }
}
