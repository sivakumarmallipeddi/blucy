#include "altimeter_message.hh"
#include "sensor_timestamp.hh"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace blucy
{
namespace
{
// Angle between a ray and the beam axis (the scan's x axis), in degrees.
double OffAxisDegrees(double horizontal, double vertical)
{
  const double cosine = std::cos(horizontal) * std::cos(vertical);
  return std::acos(std::max(-1.0, std::min(1.0, cosine))) * 180.0 / std::acos(-1.0);
}
}

std::string ScanToPayload(const ignition::msgs::LaserScan &scan)
{
  if (!scan.has_header() || !scan.header().has_stamp())
    throw std::invalid_argument("Altimeter scan has no timestamp");
  const auto timestamp = SimulationMilliseconds(scan.header());

  const double minimum = scan.range_min();
  const double maximum = scan.range_max();
  if (!std::isfinite(minimum) || !std::isfinite(maximum) ||
      minimum < 0 || minimum >= maximum)
    throw std::invalid_argument("Invalid altimeter range limits");

  const int rays = scan.ranges_size();
  if (rays < 1)
    throw std::invalid_argument("Altimeter scan has no ranges");

  // A single ray is taken as the beam axis (Fortress reports nan angle steps
  // for one-ray scans). A grid must describe its angles.
  const bool grid = rays > 1;
  const unsigned columns = grid ? scan.count() : 1;
  const unsigned rows = grid ? scan.vertical_count() : 1;
  if (grid && (columns < 1 || rows < 1 || static_cast<long>(columns) * rows != rays ||
               !std::isfinite(scan.angle_min()) || !std::isfinite(scan.vertical_angle_min()) ||
               (columns > 1 && !std::isfinite(scan.angle_step())) ||
               (rows > 1 && !std::isfinite(scan.vertical_angle_step()))))
    throw std::invalid_argument("Altimeter ray grid does not match its ranges");

  double nearest = std::numeric_limits<double>::infinity();
  for (unsigned row = 0; row < rows; ++row)
  {
    for (unsigned column = 0; column < columns; ++column)
    {
      if (grid)
      {
        const double horizontal = scan.angle_min() + (columns > 1 ? column * scan.angle_step() : 0.0);
        const double vertical =
            scan.vertical_angle_min() + (rows > 1 ? row * scan.vertical_angle_step() : 0.0);
        if (OffAxisDegrees(horizontal, vertical) > kAltimeterHalfConeDegrees + 1e-9)
          continue;  // corner of the grid, outside the conical beam
      }
      const double distance = scan.ranges(static_cast<int>(row * columns + column));
      if (std::isfinite(distance) && distance >= minimum && distance < maximum && distance < nearest)
        nearest = distance;
    }
  }

  std::ostringstream payload;
  payload.imbue(std::locale::classic());
  if (!std::isfinite(nearest))
    payload << "0 " << timestamp << " 0";
  else
    payload << std::fixed << std::setprecision(3) << nearest << ' ' << timestamp << " 1";
  return payload.str();
}
}
