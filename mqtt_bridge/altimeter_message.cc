#include "altimeter_message.hh"
#include "sensor_timestamp.hh"

#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace blucy
{
std::string ScanToPayload(const ignition::msgs::LaserScan &scan)
{
  if (!scan.has_header() || !scan.header().has_stamp())
    throw std::invalid_argument("Altimeter scan has no timestamp");
  const auto timestamp = SimulationMilliseconds(scan.header());

  if (scan.ranges_size() != 1)
    throw std::invalid_argument("Expected exactly one altimeter range");
  const double minimum = scan.range_min();
  const double maximum = scan.range_max();
  if (!std::isfinite(minimum) || !std::isfinite(maximum) ||
      minimum < 0 || minimum >= maximum)
    throw std::invalid_argument("Invalid altimeter range limits");

  const double distance = scan.ranges(0);
  std::ostringstream payload;
  payload.imbue(std::locale::classic());
  if (!std::isfinite(distance) || distance < minimum || distance >= maximum)
    payload << "0 " << timestamp << " 0";
  else
    payload << std::fixed << std::setprecision(9) << distance << ' ' << timestamp << " 1";
  return payload.str();
}
}
