#pragma once

#include <ignition/msgs/laserscan.pb.h>
#include <string>

namespace blucy
{
// Tritech PA200: 20 degree conical beam (half-angle 10 degrees), 0.7-100 m,
// 1 mm digital resolution. The device reports the nearest echo in its beam.
constexpr double kAltimeterHalfConeDegrees = 10.0;

// Converts a Gazebo altimeter scan to the firmware's pa200/range payload
// "metres timestamp valid" with 3 decimals (like the real driver). The scan
// may be one ray along the beam axis or a grid of rays; rays outside the cone
// are ignored and the nearest valid return inside it is used. No valid return
// gives "0 timestamp 0". Throws std::invalid_argument for a malformed scan.
std::string ScanToPayload(const ignition::msgs::LaserScan &scan);
}
