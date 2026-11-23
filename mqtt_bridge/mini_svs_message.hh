#pragma once

#include <ignition/msgs/double.pb.h>
#include <array>
#include <string>

namespace blucy
{
std::array<std::string, 2> DepthToMiniSvsPayloads(const ignition::msgs::Double &depth);
std::array<std::string, 2> MiniCtPayloads(const ignition::msgs::Header &header);
}
