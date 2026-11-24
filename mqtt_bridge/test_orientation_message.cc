#include "orientation_message.hh"
#include "dvl_message.hh"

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
  Check(gyroPayload[0] == "-0.250000 3456 1" &&
        gyroPayload[1] == "-0.500000 3456 1" &&
        gyroPayload[2] == "-0.750000 3456 1", "gyro axes follow roll, pitch and heading signs");
  {
    // A rotation that increases heading (clockwise from above, Gazebo yaw
    // decreasing) must give a positive yaw rate.
    ignition::msgs::IMU before = gyro, after = gyro;
    SetRpy(before, 0.1, -0.05, 0.30);
    SetRpy(after, 0.12, -0.04, 0.29);
    const auto a0 = blucy::OrientationToPayloads(before), a1 = blucy::OrientationToPayloads(after);
    ignition::msgs::IMU rates = gyro;
    rates.mutable_angular_velocity()->set_x(0.02);   // Gazebo roll increasing
    rates.mutable_angular_velocity()->set_y(0.01);   // Gazebo pitch increasing
    rates.mutable_angular_velocity()->set_z(-0.01);  // Gazebo yaw decreasing
    const auto r = blucy::GyroToPayloads(rates);
    for (int i = 0; i < 3; ++i)
    {
      const double angleChange = std::stod(a1[i]) - std::stod(a0[i]);
      const double rate = std::stod(r[i]);
      Check(angleChange * rate > 0, "gyro rate sign matches orientation angle change");
    }
    rates.mutable_angular_velocity()->set_x(0);
    rates.mutable_angular_velocity()->set_z(0);
    const auto zero = blucy::GyroToPayloads(rates);
    Check(zero[0] == "0.000000 3456 1" && zero[2] == "0.000000 3456 1", "zero rate is not printed as -0");
  }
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
