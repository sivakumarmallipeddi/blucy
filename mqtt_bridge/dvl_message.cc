#include "dvl_message.hh"
#include "sensor_timestamp.hh"

#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace blucy
{
std::array<std::string, 2> DvlToPayloads(const ignition::msgs::Param &dvl)
{
  if (!dvl.has_header())
    throw std::invalid_argument("DVL message has no timestamp");
  const auto timestamp = SimulationMilliseconds(dvl.header());
  const auto &params = dvl.params();
  const auto validity = params.find("valid");
  if (validity == params.end() || validity->second.type() != ignition::msgs::Any::BOOLEAN)
    throw std::invalid_argument("DVL message has no boolean validity");
  const bool valid = validity->second.bool_value();
  std::array<double, 2> values{0, 0};
  if (valid)
  {
    const auto velocity = params.find("velocity");
    if (velocity == params.end() || velocity->second.type() != ignition::msgs::Any::VECTOR3D ||
        !velocity->second.has_vector3d_value())
      throw std::invalid_argument("Valid DVL message has no velocity");
    const auto &vector = velocity->second.vector3d_value();
    if (!std::isfinite(vector.x()) || !std::isfinite(vector.y()) || !std::isfinite(vector.z()))
      throw std::invalid_argument("DVL velocity is not finite");
    values = {vector.x(), -vector.y()};
  }
  std::array<std::string, 2> payloads;
  for (std::size_t i = 0; i < values.size(); ++i)
  {
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::fixed << std::setprecision(9) << values[i] << ' ' << timestamp << ' ' << (valid ? 1 : 0);
    payloads[i] = stream.str();
  }
  return payloads;
}
}
