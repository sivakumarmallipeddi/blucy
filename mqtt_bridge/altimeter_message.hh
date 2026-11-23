#pragma once

#include <ignition/msgs/laserscan.pb.h>
#include <string>

namespace blucy
{
std::string ScanToPayload(const ignition::msgs::LaserScan &scan);
}
