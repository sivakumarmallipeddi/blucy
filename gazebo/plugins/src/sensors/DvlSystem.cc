#include <ignition/common/Console.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/Sensor.hh>
#include <ignition/msgs/laserscan.pb.h>
#include <ignition/msgs/param.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace blucy_plugins
{
class DvlSystem : public ignition::gazebo::System,
                  public ignition::gazebo::ISystemConfigure,
                  public ignition::gazebo::ISystemPostUpdate
{
  using Duration = std::chrono::steady_clock::duration;

  struct State
  {
    Duration time;
    ignition::math::Pose3d pose;
    ignition::math::Vector3d velocity;
  };

public:
  void Configure(const ignition::gazebo::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &,
                 ignition::gazebo::EntityComponentManager &ecm,
                 ignition::gazebo::EventManager &) override
  {
    const auto parent = ecm.Component<ignition::gazebo::components::ParentEntity>(entity);
    const auto pose = ecm.Component<ignition::gazebo::components::Pose>(entity);
    if (!ecm.Component<ignition::gazebo::components::Sensor>(entity) || !parent || !pose ||
        !ecm.Component<ignition::gazebo::components::Link>(parent->Data()))
    {
      ignerr << "[DvlSystem] Plugin must be attached to a sensor on a link.\n";
      return;
    }
    this->sensorPose = pose->Data();
    this->link = parent->Data();
    ignition::gazebo::Link(this->link).EnableVelocityChecks(ecm);
    this->publisher = this->node.Advertise<ignition::msgs::Param>("/blucy/sensors/dvl");
    if (!this->publisher ||
        !this->node.Subscribe("/blucy/internal/dvl_beams", &DvlSystem::OnScan, this))
    {
      ignerr << "[DvlSystem] Failed to create DVL transport endpoints.\n";
      this->link = ignition::gazebo::kNullEntity;
      return;
    }
  }

  void PostUpdate(const ignition::gazebo::UpdateInfo &info,
                  const ignition::gazebo::EntityComponentManager &ecm) override
  {
    if (info.paused || this->link == ignition::gazebo::kNullEntity)
      return;

    if (this->lastStep && info.simTime < *this->lastStep)
    {
      this->history.clear();
      this->lastScan.reset();
      this->lastOutput.reset();
      this->lastHeartbeat.reset();
      std::lock_guard<std::mutex> lock(this->mutex);
      this->scan.reset();
    }
    this->lastStep = info.simTime;
    const auto velocity = ignition::gazebo::Link(this->link).WorldLinearVelocity(
        ecm, this->sensorPose.Pos());
    if (velocity)
      this->history.push_back({info.simTime,
          ignition::gazebo::worldPose(this->link, ecm) * this->sensorPose, *velocity});
    while (!this->history.empty() &&
           info.simTime - this->history.front().time > std::chrono::seconds(3))
      this->history.pop_front();

    std::optional<ignition::msgs::LaserScan> scan;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      scan = this->scan;
    }
    if (scan && scan->has_header() && scan->header().has_stamp())
    {
      const auto &stamp = scan->header().stamp();
      const Duration time = std::chrono::seconds(stamp.sec()) +
                            std::chrono::nanoseconds(stamp.nsec());
      if (time <= info.simTime && (!this->lastScan || time > *this->lastScan))
      {
        this->lastScan = time;
        if (info.simTime - time <= std::chrono::milliseconds(1500) &&
            (!this->lastOutput || time > *this->lastOutput))
          this->PublishScan(*scan, time);
      }
    }
    if ((!this->lastOutput || info.simTime - *this->lastOutput >= std::chrono::milliseconds(1500)) &&
        (!this->lastHeartbeat || info.simTime - *this->lastHeartbeat >= std::chrono::milliseconds(500)))
    {
      this->PublishInvalid(info.simTime, "beam data unavailable or stale");
      this->lastHeartbeat = info.simTime;
    }
  }

private:
  void OnScan(const ignition::msgs::LaserScan &msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->scan = msg;
  }

  ignition::msgs::Param MakeMessage(Duration time, bool valid, const std::string &status)
  {
    ignition::msgs::Param msg;
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(time);
    msg.mutable_header()->mutable_stamp()->set_sec(seconds.count());
    msg.mutable_header()->mutable_stamp()->set_nsec(
        std::chrono::duration_cast<std::chrono::nanoseconds>(time - seconds).count());
    auto *frame = msg.mutable_header()->add_data();
    frame->set_key("frame_id");
    frame->add_value("blucy::dvl");
    auto &validParam = (*msg.mutable_params())["valid"];
    validParam.set_type(ignition::msgs::Any::BOOLEAN);
    validParam.set_bool_value(valid);
    auto &statusParam = (*msg.mutable_params())["status"];
    statusParam.set_type(ignition::msgs::Any::STRING);
    statusParam.set_string_value(status);
    return msg;
  }

  void PublishInvalid(Duration time, const std::string &reason)
  {
    auto msg = this->MakeMessage(time, false, reason);
    this->publisher.Publish(msg);
    this->lastOutput = time;
  }

  void PublishScan(const ignition::msgs::LaserScan &scan, Duration time)
  {
    if (scan.count() != 2 || scan.vertical_count() != 2 || scan.ranges_size() != 4)
    {
      this->PublishInvalid(time, "invalid beam scan shape");
      return;
    }
    double total = 0;
    for (double range : scan.ranges())
    {
      if (!std::isfinite(range) || range < scan.range_min() || range > scan.range_max())
      {
        this->PublishInvalid(time, "one or more beams have no return");
        return;
      }
      total += range;
    }
    const auto state = std::lower_bound(this->history.begin(), this->history.end(), time,
        [](const State &item, Duration target) { return item.time < target; });
    if (state == this->history.end() || state->time != time)
    {
      this->PublishInvalid(time, "sensor pose or velocity unavailable at scan time");
      return;
    }
    const auto localVelocity = state->pose.Rot().RotateVectorReverse(state->velocity);
    auto msg = this->MakeMessage(time, true, "four geometric returns; static targets assumed");
    auto &velocity = (*msg.mutable_params())["velocity"];
    velocity.set_type(ignition::msgs::Any::VECTOR3D);
    velocity.mutable_vector3d_value()->set_x(localVelocity.X());
    velocity.mutable_vector3d_value()->set_y(localVelocity.Y());
    velocity.mutable_vector3d_value()->set_z(localVelocity.Z());
    auto &mean = (*msg.mutable_params())["mean_beam_range"];
    mean.set_type(ignition::msgs::Any::DOUBLE);
    mean.set_double_value(total / 4.0);
    for (int i = 0; i < scan.ranges_size(); ++i)
    {
      auto &beam = (*msg.mutable_params())["beam_" + std::to_string(i + 1) + "_range"];
      beam.set_type(ignition::msgs::Any::DOUBLE);
      beam.set_double_value(scan.ranges(i));
    }
    this->publisher.Publish(msg);
    this->lastOutput = time;
  }

  ignition::gazebo::Entity link{ignition::gazebo::kNullEntity};
  ignition::math::Pose3d sensorPose;
  std::mutex mutex;
  std::optional<ignition::msgs::LaserScan> scan;
  std::deque<State> history;
  std::optional<Duration> lastStep;
  std::optional<Duration> lastScan;
  std::optional<Duration> lastOutput;
  std::optional<Duration> lastHeartbeat;
  ignition::transport::Node node;
  ignition::transport::Node::Publisher publisher;
};
}

IGNITION_ADD_PLUGIN(blucy_plugins::DvlSystem,
                    ignition::gazebo::System,
                    blucy_plugins::DvlSystem::ISystemConfigure,
                    blucy_plugins::DvlSystem::ISystemPostUpdate)
