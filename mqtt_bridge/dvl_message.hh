#pragma once

#include <ignition/msgs/param.pb.h>
#include <array>
#include <string>

namespace blucy
{
std::array<std::string, 2> DvlToPayloads(const ignition::msgs::Param &dvl);
}
