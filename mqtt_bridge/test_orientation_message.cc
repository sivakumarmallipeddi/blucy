#include "orientation_message.hh"
#include "dvl_message.hh"
#include "clock_probe_guard.hh"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
void Check(bool condition, const char *description)
{
  if (!condition)
  {
    std::cerr << "Failed: " << description << '\n';
    std::exit(1);
  }
}

bool Rejected(const ignition::msgs::IMU &imu)
{
  try { blucy::OrientationToPayloads(imu); return false; }
  catch (const std::invalid_argument &) { return true; }
}

bool RejectedDvl(const ignition::msgs::Param &dvl)
{
  try { blucy::DvlToPayloads(dvl); return false; }
  catch (const std::invalid_argument &) { return true; }
}

bool RejectedGyro(const ignition::msgs::IMU &imu)
{
  try { blucy::GyroToPayloads(imu); return false; }
  catch (const std::invalid_argument &) { return true; }
}

void SetRpy(ignition::msgs::IMU &imu, double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  auto *q = imu.mutable_orientation();
  q->set_w(cr * cp * cy + sr * sp * sy);
  q->set_x(sr * cp * cy - cr * sp * sy);
  q->set_y(cr * sp * cy + sr * cp * sy);
  q->set_z(cr * cp * sy - sr * sp * cy);
}
}

int main()
{
  using namespace std::chrono_literals;
  blucy::ClockProbeGuard guard;
  const blucy::ClockProbeGuard::Time start{};
  guard.Clock(100, start);
  guard.Stats(0, false, start);
  guard.Clock(200, start + 1s);
  guard.Stats(1000, false, start + 1s);
  Check(guard.Ready() && guard.Timestamp() == 200, "healthy clock and simulation rate");
  guard.CheckSensorTime(500);
  bool rejectedOldSensor = false;
  try { guard.CheckSensorTime(0); }
  catch (const std::runtime_error &) { rejectedOldSensor = true; }
  Check(!rejectedOldSensor, "one-second sensor time difference accepted");
  try { guard.CheckSensorTime(2001); }
  catch (const std::runtime_error &) { rejectedOldSensor = true; }
  Check(rejectedOldSensor, "sensor time outside statistics window rejected");
  guard.Stats(1500, false, start + 2s);
  Check(!guard.Ready(), "slow simulation gates publishing");
  bool rejectedSlow = false;
  try { guard.Stats(2500, false, start + 4s); }
  catch (const std::runtime_error &) { rejectedSlow = true; }
  Check(rejectedSlow, "persistent slow simulation fails");
  bool rejectedPause = false;
  try { guard.Stats(2500, true, start + 4s); }
  catch (const std::runtime_error &) { rejectedPause = true; }
  Check(rejectedPause, "paused simulation fails");
  bool rejectedStale = false;
  try { guard.Check(start + 3s); }
  catch (const std::runtime_error &) { rejectedStale = true; }
  Check(rejectedStale, "stale clock fails");
  bool rejectedReset = false;
  try { guard.Clock(199, start + 2s); }
  catch (const std::runtime_error &) { rejectedReset = true; }
  Check(rejectedReset, "clock regression fails");
  blucy::ClockProbeGuard staleStats;
  staleStats.Stats(0, false, start);
  bool rejectedStaleStats = false;
  try { staleStats.Check(start + 2s); }
  catch (const std::runtime_error &) { rejectedStaleStats = true; }
  Check(rejectedStaleStats, "stale Gazebo statistics fail");
  blucy::ClockProbeGuard recovery;
  recovery.Stats(0, false, start);
  recovery.Stats(500, false, start + 1s);
  recovery.Stats(1500, false, start + 2s);
  recovery.Clock(100, start + 1s);
  recovery.Clock(200, start + 2s);
  Check(recovery.Ready(), "speed recovery resumes publishing");

  ignition::msgs::IMU imu;
  imu.mutable_header()->mutable_stamp()->set_sec(12);
  imu.mutable_header()->mutable_stamp()->set_nsec(345678901);
  const double pi = std::acos(-1.0);
  SetRpy(imu, pi / 6, -pi / 9, pi / 2);
  const auto payload = blucy::OrientationToPayloads(imu);
  Check(payload[0] == "-30.000000000 12345 1", "roll sign");
  Check(payload[1] == "-20.000000000 12345 1", "pitch sign");
  Check(payload[2] == "270.000000000 12345 1", "heading sign and wrap");
  Check(blucy::OrientationToPayloads(imu, 765)[0] == "-30.000000000 765 1",
        "explicit firmware timestamp");
  SetRpy(imu, 0, 0, -pi / 2);
  Check(std::abs(std::stod(blucy::OrientationToPayloads(imu)[2]) - 90) < 1e-8,
        "clockwise heading");
  SetRpy(imu, 0, 0, 1e-12);
  Check(std::stod(blucy::OrientationToPayloads(imu)[2]) == 0,
        "heading rounding at 360 degrees");
  SetRpy(imu, 0, pi / 2, 0);
  Check(Rejected(imu), "Euler singularity");
  imu.mutable_orientation()->set_w(0);
  imu.mutable_orientation()->set_x(0);
  imu.mutable_orientation()->set_y(0);
  imu.mutable_orientation()->set_z(0);
  Check(Rejected(imu), "zero quaternion");
  imu.mutable_orientation()->set_w(std::numeric_limits<double>::quiet_NaN());
  Check(Rejected(imu), "nonfinite quaternion");
  SetRpy(imu, 0, 0, 0);
  imu.mutable_header()->mutable_stamp()->set_nsec(1000000000);
  Check(Rejected(imu), "invalid timestamp");
  imu.mutable_header()->clear_stamp();
  Check(Rejected(imu), "missing timestamp");
  imu.mutable_header()->mutable_stamp()->set_sec(0);
  imu.clear_orientation();
  Check(Rejected(imu), "missing orientation");

  ignition::msgs::IMU gyro;
  gyro.mutable_header()->mutable_stamp()->set_sec(3);
  gyro.mutable_header()->mutable_stamp()->set_nsec(456789000);
  gyro.mutable_angular_velocity()->set_x(0.25);
  gyro.mutable_angular_velocity()->set_y(-0.5);
  gyro.mutable_angular_velocity()->set_z(0.75);
  const auto gyroPayload = blucy::GyroToPayloads(gyro);
  Check(gyroPayload[0] == "0.250000 3456 1" &&
        gyroPayload[1] == "-0.500000 3456 1" &&
        gyroPayload[2] == "0.750000 3456 1", "gyro axes and timestamp");
  gyro.mutable_angular_velocity()->set_y(std::numeric_limits<double>::quiet_NaN());
  Check(RejectedGyro(gyro), "nonfinite gyro");
  gyro.mutable_angular_velocity()->set_y(0);
  gyro.mutable_header()->mutable_stamp()->set_nsec(1000000000);
  Check(RejectedGyro(gyro), "invalid gyro timestamp");
  gyro.clear_header();
  Check(RejectedGyro(gyro), "missing gyro timestamp");
  gyro.mutable_header()->mutable_stamp()->set_sec(0);
  gyro.clear_angular_velocity();
  Check(RejectedGyro(gyro), "missing gyro vector");

  ignition::msgs::Param dvl;
  dvl.mutable_header()->mutable_stamp()->set_sec(3);
  dvl.mutable_header()->mutable_stamp()->set_nsec(456000000);
  auto &valid = (*dvl.mutable_params())["valid"];
  valid.set_type(ignition::msgs::Any::BOOLEAN);
  valid.set_bool_value(true);
  auto &velocity = (*dvl.mutable_params())["velocity"];
  velocity.set_type(ignition::msgs::Any::VECTOR3D);
  velocity.mutable_vector3d_value()->set_x(1.25);
  velocity.mutable_vector3d_value()->set_y(0.5);
  const auto dvlPayload = blucy::DvlToPayloads(dvl);
  Check(dvlPayload[0] == "1.250000000 3456 1", "DVL surge");
  Check(dvlPayload[1] == "-0.500000000 3456 1", "DVL sway frame conversion");
  valid.set_bool_value(false);
  dvl.mutable_params()->erase("velocity");
  const auto invalid = blucy::DvlToPayloads(dvl);
  Check(invalid[0] == "0.000000000 3456 0" && invalid[1] == "0.000000000 3456 0",
        "DVL no bottom produces invalid values");
  valid.set_bool_value(true);
  Check(RejectedDvl(dvl), "valid DVL without velocity");
  auto &badVelocity = (*dvl.mutable_params())["velocity"];
  badVelocity.set_type(ignition::msgs::Any::VECTOR3D);
  badVelocity.mutable_vector3d_value()->set_x(std::numeric_limits<double>::quiet_NaN());
  Check(RejectedDvl(dvl), "nonfinite DVL velocity");
  dvl.mutable_header()->mutable_stamp()->set_nsec(1000000000);
  Check(RejectedDvl(dvl), "invalid DVL timestamp");
  dvl.clear_header();
  Check(RejectedDvl(dvl), "missing DVL timestamp");
}
