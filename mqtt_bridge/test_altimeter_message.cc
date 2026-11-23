#include "altimeter_message.hh"

#include <cstdlib>
#include <cstdint>
#include <iostream>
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

int main()
{
  ignition::msgs::LaserScan scan;
  scan.mutable_header()->mutable_stamp()->set_sec(12);
  scan.mutable_header()->mutable_stamp()->set_nsec(345678901);
  scan.set_range_min(0.3);
  scan.set_range_max(100);
  scan.add_ranges(45.25);
  Check(blucy::ScanToPayload(scan) == "45.250000000 12345 1", "valid range");
  scan.mutable_header()->mutable_stamp()->set_sec(0);
  scan.mutable_header()->mutable_stamp()->set_nsec(0);
  scan.set_ranges(0, 1);
  Check(blucy::ScanToPayload(scan) == "1.000000000 0 1", "zero simulation time");
  scan.set_ranges(0, 0.3);
  Check(blucy::ScanToPayload(scan) == "0.300000000 0 1", "minimum range");
  for (const double distance : {std::numeric_limits<double>::infinity(),
       -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN(),
       100.0, 101.0, 0.2})
  {
    scan.set_ranges(0, distance);
    Check(blucy::ScanToPayload(scan) == "0 0 0", "invalid range");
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
  scan.set_range_max(0.3);
  Check(Rejected(scan), "invalid range limits");
  scan.set_range_max(100);
  scan.clear_header();
  Check(Rejected(scan), "missing timestamp");
  return 0;
}
