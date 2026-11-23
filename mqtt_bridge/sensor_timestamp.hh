#pragma once

#include <ignition/msgs/header.pb.h>

#include <cstdint>
#include <limits>
#include <stdexcept>

namespace blucy
{
inline std::uint64_t SimulationMilliseconds(const ignition::msgs::Header &header)
{
  if (!header.has_stamp())
    throw std::invalid_argument("Sensor message has no timestamp");
  const auto &stamp = header.stamp();
  if (stamp.sec() < 0 || stamp.nsec() < 0 || stamp.nsec() >= 1000000000)
    throw std::invalid_argument("Invalid Gazebo simulation timestamp");
  const auto seconds = static_cast<std::uint64_t>(stamp.sec());
  const auto milliseconds = static_cast<std::uint64_t>(stamp.nsec() / 1000000);
  if (seconds > (std::numeric_limits<std::uint64_t>::max() - milliseconds) / 1000)
    throw std::invalid_argument("Gazebo simulation timestamp is too large");
  return seconds * 1000 + milliseconds;
}
}
