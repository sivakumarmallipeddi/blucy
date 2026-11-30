#include <ignition/common/Console.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/Sensor.hh>
#include <ignition/msgs/double.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

namespace blucy_plugins
{
class DepthSystem : public ignition::gazebo::System,
                    public ignition::gazebo::ISystemConfigure,
                    public ignition::gazebo::ISystemPostUpdate
{
public:
  void Configure(const ignition::gazebo::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 ignition::gazebo::EntityComponentManager &ecm,
                 ignition::gazebo::EventManager &) override
  {
    if (!sdf->HasElement("surface_z"))
    {
      ignerr << "[DepthSystem] surface_z is required.\n";
      return;
    }
    this->surfaceZ = sdf->Get<double>("surface_z");
    if (!std::isfinite(this->surfaceZ))
    {
      ignerr << "[DepthSystem] surface_z must be finite.\n";
      return;
    }
    if (!ecm.Component<ignition::gazebo::components::Sensor>(entity) ||
        !ecm.Component<ignition::gazebo::components::Pose>(entity))
    {
      ignerr << "[DepthSystem] Plugin must be attached to a sensor with a pose.\n";
      return;
    }
    // How often a depth sample is published, in Hz (default 10). The real
    // miniSVS on the vehicle reports at 2 Hz (log009), so the URDF sets 2.
    const double rate = sdf->Get<double>("update_rate", 10.0).first;
    if (!std::isfinite(rate) || rate <= 0.0)
    {
      ignerr << "[DepthSystem] update_rate must be a positive number of Hz.\n";
      return;
    }
    this->period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / rate));
    ignmsg << "[DepthSystem] Publishing depth at " << rate << " Hz.\n";
    this->sensor = entity;
    this->publisher = this->node.Advertise<ignition::msgs::Double>("/blucy/sensors/depth");
    if (!this->publisher)
    {
      ignerr << "[DepthSystem] Could not advertise depth topic.\n";
      this->sensor = ignition::gazebo::kNullEntity;
    }
  }

  void PostUpdate(const ignition::gazebo::UpdateInfo &info,
                  const ignition::gazebo::EntityComponentManager &ecm) override
  {
    if (info.paused || this->sensor == ignition::gazebo::kNullEntity ||
        !ecm.Component<ignition::gazebo::components::Pose>(this->sensor))
      return;
    if (this->published && info.simTime >= this->lastPublish &&
        info.simTime - this->lastPublish < this->period)
      return;
    const auto pose = ignition::gazebo::worldPose(this->sensor, ecm);
    ignition::msgs::Double depth;
    depth.set_data(std::max(0.0, this->surfaceZ - pose.Pos().Z()));
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(info.simTime);
    depth.mutable_header()->mutable_stamp()->set_sec(seconds.count());
    depth.mutable_header()->mutable_stamp()->set_nsec(
        std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime - seconds).count());
    this->publisher.Publish(depth);
    this->lastPublish = info.simTime;
    this->published = true;
  }

private:
  ignition::gazebo::Entity sensor{ignition::gazebo::kNullEntity};
  ignition::transport::Node node;
  ignition::transport::Node::Publisher publisher;
  double surfaceZ{0.0};
  std::chrono::steady_clock::duration period{std::chrono::milliseconds(100)};
  std::chrono::steady_clock::duration lastPublish{};
  bool published{false};
};
}

IGNITION_ADD_PLUGIN(blucy_plugins::DepthSystem,
                    ignition::gazebo::System,
                    blucy_plugins::DepthSystem::ISystemConfigure,
                    blucy_plugins::DepthSystem::ISystemPostUpdate)
