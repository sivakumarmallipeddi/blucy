#include "mini_svs_message.hh"

#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>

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

bool Rejected(const ignition::msgs::Double &depth)
{
  try { blucy::DepthToMiniSvsPayloads(depth); return false; }
  catch (const std::invalid_argument &) { return true; }
}
}

int main()
{
  ignition::msgs::Double depth;
  depth.mutable_header()->mutable_stamp()->set_sec(12);
  depth.mutable_header()->mutable_stamp()->set_nsec(345678901);
  depth.set_data(0);
  auto payload = blucy::DepthToMiniSvsPayloads(depth);
  Check(payload[0] == "10.130 12345 1", "surface pressure");
  Check(payload[1] == "1509.046 12345 1", "sound speed and timestamp");
  const auto miniCt = blucy::MiniCtPayloads(depth.header());
  Check(miniCt[0] == "14.437 12345 1" && miniCt[1] == "44.980 12345 1",
        "miniCT payloads share simulation timestamp");
  depth.set_data(5);
  Check(blucy::DepthToMiniSvsPayloads(depth)[0] == "15.156 12345 1", "five metre pressure");
  depth.set_data(-1);
  Check(Rejected(depth), "negative depth");
  depth.set_data(std::numeric_limits<double>::quiet_NaN());
  Check(Rejected(depth), "nonfinite depth");
  depth.set_data(std::numeric_limits<double>::max());
  Check(Rejected(depth), "pressure overflow");
  depth.set_data(0);
  depth.mutable_header()->mutable_stamp()->set_nsec(1000000000);
  Check(Rejected(depth), "invalid timestamp");
  try
  {
    blucy::MiniCtPayloads(depth.header());
    Check(false, "miniCT rejects invalid timestamp");
  }
  catch (const std::invalid_argument &) {}
  depth.clear_header();
  Check(Rejected(depth), "missing timestamp");
}
