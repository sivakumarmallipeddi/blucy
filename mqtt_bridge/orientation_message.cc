#include "orientation_message.hh"
#include "sensor_timestamp.hh"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace blucy
{
std::array<std::string, 3> GyroToPayloads(const ignition::msgs::IMU &imu)
{
  if (!imu.has_header() || !imu.has_angular_velocity())
    throw std::invalid_argument("IMU message has no header or angular velocity");
  const auto timestamp = SimulationMilliseconds(imu.header());
  const auto &gyro = imu.angular_velocity();
  // Each rate is the time derivative of the matching angle that
  // OrientationToPayloads sends: roll = -Gazebo roll, pitch = +Gazebo pitch,
  // heading = -Gazebo yaw. So X = -wx, Y = +wy, Z = -wz. Without this, yaw
  // rate had the opposite sign to heading (measured in the open-loop check),
  // which would make the heading controller's derivative term unstable.
  // 0.0 - v avoids printing "-0.000000" for a zero rate.
  const std::array<double, 3> values{0.0 - gyro.x(), gyro.y(), 0.0 - gyro.z()};
  std::array<std::string, 3> payloads;
  for (std::size_t i = 0; i < values.size(); ++i)
  {
    if (!std::isfinite(values[i]))
      throw std::invalid_argument("IMU angular velocity is not finite");
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::fixed << std::setprecision(6) << values[i] << ' ' << timestamp << " 1";
    payloads[i] = stream.str();
  }
  return payloads;
}

std::array<std::string, 3> OrientationToPayloads(const ignition::msgs::IMU &imu)
{
  if (!imu.has_header())
    throw std::invalid_argument("IMU message has no header or orientation");
  return OrientationToPayloads(imu, SimulationMilliseconds(imu.header()));
}

std::array<std::string, 3> OrientationToPayloads(const ignition::msgs::IMU &imu, std::uint64_t timestamp)
{
  if (!imu.has_header() || !imu.has_orientation())
    throw std::invalid_argument("IMU message has no header or orientation");
  SimulationMilliseconds(imu.header());
  const auto &q = imu.orientation();
  const double norm = std::hypot(std::hypot(q.w(), q.x()), std::hypot(q.y(), q.z()));
  if (!std::isfinite(norm) || norm < 1e-12)
    throw std::invalid_argument("Invalid IMU quaternion");
  const double w = q.w() / norm, x = q.x() / norm, y = q.y() / norm, z = q.z() / norm;
  const double sinPitch = std::clamp(2 * (w * y - z * x), -1.0, 1.0);
  if (1 - std::abs(sinPitch) < 1e-12)
    throw std::invalid_argument("IMU pitch is at the Euler-angle singularity");
  const double radiansToDegrees = 180.0 / std::acos(-1.0);
  const double roll = -std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * radiansToDegrees;
  const double pitch = std::asin(sinPitch) * radiansToDegrees;
  double heading = -std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * radiansToDegrees;
  if (heading < 0)
    heading += 360;
  if (heading >= 360.0 - 0.0000000005)
    heading = 0;
  std::array<std::string, 3> payloads;
  const std::array<double, 3> values{roll, pitch, heading};
  for (std::size_t i = 0; i < values.size(); ++i)
  {
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::fixed << std::setprecision(9) << values[i] << ' ' << timestamp << " 1";
    payloads[i] = stream.str();
  }
  return payloads;
}
}
