#pragma once

#include <ignition/msgs/imu.pb.h>
#include <array>
#include <cstdint>
#include <string>

namespace blucy
{
std::array<std::string, 3> OrientationToPayloads(const ignition::msgs::IMU &imu);
std::array<std::string, 3> OrientationToPayloads(const ignition::msgs::IMU &imu, std::uint64_t timestamp);
std::array<std::string, 3> GyroToPayloads(const ignition::msgs::IMU &imu);
}
