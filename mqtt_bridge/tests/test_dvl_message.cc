#include "dvl_message.hh"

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

bool RejectedDvl(const ignition::msgs::Param &dvl)
{
  try { blucy::DvlToPayloads(dvl); return false; }
  catch (const std::invalid_argument &) { return true; }
}
}

int main()
{
  ignition::msgs::Param dvl;
  dvl.mutable_header()->mutable_stamp()->set_sec(3);
  dvl.mutable_header()->mutable_stamp()->set_nsec(456000000);
  auto &valid = (*dvl.mutable_params())["valid"];
  valid.set_type(ignition::msgs::Any::BOOLEAN);
  valid.set_bool_value(true);
  auto &velocity = (*dvl.mutable_params())["velocity"];
  velocity.set_type(ignition::msgs::Any::VECTOR3D);
  velocity.mutable_vector3d_value()->set_x(1.25);
  velocity.mutable_vector3d_value()->set_y(0.5);
  const auto dvlPayload = blucy::DvlToPayloads(dvl);
  Check(dvlPayload[0] == "1.250000000 3456 1", "DVL surge");
  Check(dvlPayload[1] == "-0.500000000 3456 1", "DVL sway frame conversion");
  valid.set_bool_value(false);
  dvl.mutable_params()->erase("velocity");
  const auto invalid = blucy::DvlToPayloads(dvl);
  Check(invalid[0] == "0.000000000 3456 0" && invalid[1] == "0.000000000 3456 0",
        "DVL no bottom produces invalid values");
  valid.set_bool_value(true);
  Check(RejectedDvl(dvl), "valid DVL without velocity");
  auto &badVelocity = (*dvl.mutable_params())["velocity"];
  badVelocity.set_type(ignition::msgs::Any::VECTOR3D);
  badVelocity.mutable_vector3d_value()->set_x(std::numeric_limits<double>::quiet_NaN());
  Check(RejectedDvl(dvl), "nonfinite DVL velocity");
  dvl.mutable_header()->mutable_stamp()->set_nsec(1000000000);
  Check(RejectedDvl(dvl), "invalid DVL timestamp");
  dvl.clear_header();
  Check(RejectedDvl(dvl), "missing DVL timestamp");
}
