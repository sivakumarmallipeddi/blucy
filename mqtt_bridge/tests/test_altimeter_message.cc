#include "altimeter_message.hh"

#include <cstdlib>
#include <cstdint>
#include <iostream>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
void Check(bool condition, const char *description)
{
  if (!condition)
  {
    std::cerr << "Failed: " << description << '\n';
    std::exit(1);
  }
}

bool Rejected(const ignition::msgs::LaserScan &scan)
{
  try
  {
    blucy::ScanToPayload(scan);
    return false;
  }
  catch (const std::invalid_argument &)
  {
    return true;
  }
}
}

// A PA200-like grid: n x n rays spanning +/- span_deg around the beam axis.
ignition::msgs::LaserScan Grid(int n, double span_deg, double fill)
{
  const double span = span_deg * std::acos(-1.0) / 180.0;
  ignition::msgs::LaserScan scan;
  scan.mutable_header()->mutable_stamp()->set_sec(2);
  scan.set_range_min(0.7);
  scan.set_range_max(100);
  scan.set_count(n);
  scan.set_vertical_count(n);
  scan.set_angle_min(-span);
  scan.set_angle_step(2 * span / (n - 1));
  scan.set_vertical_angle_min(-span);
  scan.set_vertical_angle_step(2 * span / (n - 1));
  for (int i = 0; i < n * n; ++i)
    scan.add_ranges(fill);
  return scan;
}

int main()
{
  // Single ray along the beam axis (PA200 limits 0.7-100 m, 3 decimals).
  ignition::msgs::LaserScan scan;
  scan.mutable_header()->mutable_stamp()->set_sec(12);
  scan.mutable_header()->mutable_stamp()->set_nsec(345678901);
  scan.set_range_min(0.7);
  scan.set_range_max(100);
  scan.add_ranges(45.25);
  Check(blucy::ScanToPayload(scan) == "45.250 12345 1", "valid range, 3 decimals");
  scan.set_ranges(0, 29.6774);
  Check(blucy::ScanToPayload(scan) == "29.677 12345 1", "rounded to 1 mm like the real driver");
  scan.mutable_header()->mutable_stamp()->set_sec(0);
  scan.mutable_header()->mutable_stamp()->set_nsec(0);
  scan.set_ranges(0, 1);
  Check(blucy::ScanToPayload(scan) == "1.000 0 1", "zero simulation time");
  scan.set_ranges(0, 0.7);
  Check(blucy::ScanToPayload(scan) == "0.700 0 1", "minimum range 0.7 m");
  for (const double distance : {std::numeric_limits<double>::infinity(),
       -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN(),
       100.0, 101.0, 0.69, 0.3})
  {
    scan.set_ranges(0, distance);
    Check(blucy::ScanToPayload(scan) == "0 0 0", "invalid range");
  }

  // 20 degree cone: nearest echo inside the cone; grid corners outside it are ignored.
  {
    auto cone = Grid(11, 10.0, 50.0);
    Check(blucy::ScanToPayload(cone) == "50.000 2000 1", "uniform grid");
    cone.set_ranges(60, 44.0);  // centre ray (row 5, column 5)
    cone.set_ranges(5, 43.0);   // edge of the cone: row 0, column 5 = (0, -10 deg), 10.0 deg off axis
    cone.set_ranges(3, 40.0);   // row 0, column 3 = (-4, -10 deg), 10.8 deg off axis: just outside
    Check(blucy::ScanToPayload(cone) == "43.000 2000 1", "nearest echo inside the cone");
    cone.set_ranges(0, 30.0);   // corner (10, 10 deg): 14.1 deg off axis, outside the cone
    cone.set_ranges(120, 30.0); // opposite corner
    Check(blucy::ScanToPayload(cone) == "43.000 2000 1", "corners outside the cone ignored");
    cone.set_ranges(60, 0.5);   // closer than 0.7 m: no valid echo from that ray
    Check(blucy::ScanToPayload(cone) == "43.000 2000 1", "returns below 0.7 m ignored");
    auto none = Grid(11, 10.0, std::numeric_limits<double>::infinity());
    none.set_ranges(0, 20.0);   // only a corner ray has a return
    Check(blucy::ScanToPayload(none) == "0 2000 0", "no return inside the cone is invalid");
    auto bad = Grid(11, 10.0, 50.0);
    bad.set_count(10);
    Check(Rejected(bad), "grid size must match the ranges");
    bad = Grid(11, 10.0, 50.0);
    bad.set_angle_step(std::numeric_limits<double>::quiet_NaN());
    Check(Rejected(bad), "grid needs finite angles");
  }

  scan.clear_ranges();
  Check(Rejected(scan), "missing range");
  scan.add_ranges(1);
  scan.mutable_header()->mutable_stamp()->set_nsec(1000000000);
  Check(Rejected(scan), "invalid nanoseconds");
  scan.mutable_header()->mutable_stamp()->set_nsec(0);
  scan.mutable_header()->mutable_stamp()->set_sec(-1);
  Check(Rejected(scan), "negative timestamp");
  scan.mutable_header()->mutable_stamp()->set_sec(std::numeric_limits<std::int64_t>::max());
  Check(Rejected(scan), "overflowing timestamp");
  scan.mutable_header()->mutable_stamp()->set_sec(0);
  scan.set_range_max(0.7);
  Check(Rejected(scan), "invalid range limits");
  scan.set_range_max(100);
  scan.clear_header();
  Check(Rejected(scan), "missing timestamp");
  return 0;
}
