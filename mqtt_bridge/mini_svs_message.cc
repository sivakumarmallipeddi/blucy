#include "mini_svs_message.hh"
#include "sensor_timestamp.hh"

#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace blucy
{
std::array<std::string, 2> MiniCtPayloads(const ignition::msgs::Header &header)
{
  const auto timestamp = std::to_string(SimulationMilliseconds(header));
  return {"14.437 " + timestamp + " 1", "44.980 " + timestamp + " 1"};
}

std::array<std::string, 2> DepthToMiniSvsPayloads(const ignition::msgs::Double &depth)
{
  if (!depth.has_header())
    throw std::invalid_argument("Depth has no timestamp");
  const auto timestamp = SimulationMilliseconds(depth.header());
  if (!std::isfinite(depth.data()) || depth.data() < 0)
    throw std::invalid_argument("Depth must be finite and nonnegative");
  const double pressure = 10.13 + 1025.0 * 9.80665 * depth.data() / 10000.0;
  if (!std::isfinite(pressure))
    throw std::invalid_argument("Calculated pressure is not finite");
  std::array<std::string, 2> result;
  const std::array<double, 2> values{pressure, 1509.046};
  for (std::size_t i = 0; i < values.size(); ++i)
  {
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::fixed << std::setprecision(3) << values[i] << ' ' << timestamp << " 1";
    result[i] = stream.str();
  }
  return result;
}
}
