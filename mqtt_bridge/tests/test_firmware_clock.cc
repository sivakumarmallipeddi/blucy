#include "firmware_clock.hh"

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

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

template <typename F>
bool Throws(F function)
{
  try { function(); return false; }
  catch (const std::invalid_argument &) { return true; }
}

using Gate = blucy::FirmwareClockGate;
using namespace std::chrono_literals;
const Gate::Time t0 = Gate::Time{} + 100s;

// Clock advancing and Gazebo running at real time from t0 to t0 + 1 s.
Gate Healthy()
{
  Gate gate;
  gate.Clock(1000, t0);
  gate.Stats(5000, false, t0);
  gate.Clock(1100, t0 + 1s);
  gate.Stats(6000, false, t0 + 1s);
  return gate;
}
}

int main()
{
  std::string reason;

  // Payload helpers.
  Check(blucy::ParseFirmwareClockPayload("2206 0 0") == 2206, "clock payload parsed");
  Check(Throws([] { blucy::ParseFirmwareClockPayload("2206 0 1"); }), "clock payload valid field must be 0");
  Check(Throws([] { blucy::ParseFirmwareClockPayload("-1 0 0"); }), "negative clock rejected");
  Check(Throws([] { blucy::ParseFirmwareClockPayload("12  0 0"); }), "double space rejected");
  Check(Throws([] { blucy::ParseFirmwareClockPayload("12 0 0 x"); }), "extra field rejected");
  Check(blucy::RestampPayload("-1.5 6123 1", 2206) == "-1.5 2206 1", "timestamp field replaced");
  Check(blucy::RestampPayload("0 6123 0", 7) == "0 7 0", "invalid-sample payload restamped");
  Check(Throws([] { blucy::RestampPayload("1.0 6123", 1); }), "two-field payload rejected");
  Check(Throws([] { blucy::RestampPayload("1.0 x 1", 1); }), "non-numeric timestamp rejected");

  // Healthy: stamped with the latest firmware clock value.
  {
    auto gate = Healthy();
    const auto stamp = gate.Stamp(6000, t0 + 1s, reason);
    Check(stamp && *stamp == 1100 && reason.empty(), "healthy sample stamped with firmware clock");
    Check(!gate.Stamp(7200, t0 + 1s, reason), "sample over 1 s from statistics held");
  }
  // Startup: nothing until the clock advances and speed is measured.
  {
    Gate gate;
    Check(!gate.Stamp(0, t0, reason) && reason.find("firmware clock") != std::string::npos,
          "held before any clock");
    gate.Clock(1000, t0);
    gate.Stats(5000, false, t0);
    gate.Clock(1100, t0 + 500ms);
    Check(!gate.Stamp(5000, t0 + 500ms, reason) && reason == "measuring Gazebo speed",
          "held while speed is being measured");
  }
  // Stalled clock.
  {
    auto gate = Healthy();
    gate.Stats(7000, false, t0 + 2s);
    Check(!gate.Stamp(7000, t0 + 2s + 100ms, reason) && reason == "firmware clock stalled",
          "stalled clock holds samples");
    gate.Clock(1200, t0 + 2s + 200ms);
    Check(gate.Stamp(7000, t0 + 2s + 200ms, reason).has_value(), "clock recovery resumes");
  }
  // Firmware clock restart.
  {
    auto gate = Healthy();
    gate.Clock(50, t0 + 1s + 100ms);
    Check(!gate.Stamp(6000, t0 + 1s + 100ms, reason), "clock restart holds samples");
    gate.Clock(150, t0 + 1s + 200ms);
    const auto stamp = gate.Stamp(6000, t0 + 1s + 200ms, reason);
    Check(stamp && *stamp == 150, "restarted clock used once it advances");
  }
  // Pause and resume.
  {
    auto gate = Healthy();
    gate.Stats(6000, true, t0 + 1s + 500ms);
    gate.Clock(1200, t0 + 1s + 500ms);
    Check(gate.Paused() && !gate.Stamp(6000, t0 + 1s + 500ms, reason) && reason == "Gazebo is paused",
          "pause holds samples");
    gate.Stats(6000, false, t0 + 2s);
    gate.Clock(1300, t0 + 2s);
    Check(!gate.Paused() && !gate.Stamp(6000, t0 + 2s, reason), "speed re-measured after play");
    gate.Stats(7000, false, t0 + 3s);
    gate.Clock(1400, t0 + 3s);
    Check(gate.Stamp(7000, t0 + 3s, reason).has_value(), "publishing resumes after play");
  }
  // Speed outside the range, both directions, then recovery.
  {
    auto gate = Healthy();
    gate.Stats(6600, false, t0 + 2s);
    gate.Clock(1200, t0 + 2s);
    Check(!gate.Stamp(6600, t0 + 2s, reason) && reason.find("outside") != std::string::npos,
          "slow Gazebo holds samples");
    gate.Stats(8100, false, t0 + 3s);
    gate.Clock(1300, t0 + 3s);
    Check(!gate.Stamp(8100, t0 + 3s, reason), "fast Gazebo holds samples");
    gate.Stats(9100, false, t0 + 4s);
    gate.Clock(1400, t0 + 4s);
    Check(gate.Stamp(9100, t0 + 4s, reason).has_value(), "real-time speed resumes publishing");
  }
  // Stale statistics and world reset.
  {
    auto gate = Healthy();
    gate.Clock(1200, t0 + 2s + 600ms);
    Check(!gate.Stamp(6000, t0 + 2s + 600ms, reason) && reason == "no recent Gazebo world statistics",
          "stale statistics hold samples");
    gate.Stats(100, false, t0 + 2s + 700ms);
    Check(!gate.Stamp(100, t0 + 2s + 700ms, reason), "world reset re-measures speed");
  }
  // Custom speed range and bad ranges.
  {
    Gate gate(0.5, 0.7);
    gate.Clock(1000, t0);
    gate.Stats(0, false, t0);
    gate.Clock(1100, t0 + 1s);
    gate.Stats(600, false, t0 + 1s);
    Check(gate.Stamp(600, t0 + 1s, reason).has_value(), "custom speed range");
    Check(Throws([] { Gate bad(1.0, 0.9); }), "inverted range rejected");
  }

  // Simulation mode leaves payloads untouched; firmware mode holds without data.
  {
    ignition::msgs::Header header;
    header.mutable_stamp()->set_sec(6);
    std::array<std::string, 2> payloads{"1.0 6000 1", "2.0 6000 1"};
    blucy::FirmwareClock simulation(blucy::ClockMode::Simulation, 0.95, 1.05, "test");
    Check(simulation.Apply(payloads, header) && payloads[0] == "1.0 6000 1", "simulation mode unchanged");
    Check(!simulation.HoldWatchdog(), "simulation mode never holds the watchdog");
    blucy::FirmwareClock firmware(blucy::ClockMode::Firmware, 0.95, 1.05, "test");
    Check(!firmware.Apply(payloads, header) && payloads[1] == "2.0 6000 1",
          "firmware mode holds samples until ready");
  }

  // Options.
  {
    const std::vector<std::string> flags{"--with-x", "--with-y"};
    const char *plain[] = {"bridge", "--socket", "/s"};
    const auto options = blucy::ParseBridgeOptions(3, plain, flags);
    Check(options.socket == "/s" && options.clockMode == blucy::ClockMode::Simulation &&
              options.flags.empty(),
          "default options");
    const char *full[] = {"bridge", "--socket", "/s", "--with-x", "--clock", "firmware",
                          "--min-rate", "0.9", "--with-y", "--max-rate", "1.1"};
    const auto parsed = blucy::ParseBridgeOptions(11, full, flags);
    Check(parsed.Has("--with-x") && parsed.Has("--with-y") &&
              parsed.clockMode == blucy::ClockMode::Firmware && parsed.minRate == 0.9 &&
              parsed.maxRate == 1.1,
          "all options, several flags in any order");
    const char *one[] = {"bridge", "--with-y", "--socket", "/s"};
    const auto single = blucy::ParseBridgeOptions(4, one, flags);
    Check(single.Has("--with-y") && !single.Has("--with-x"), "only the given flag is set");
    const char *noSocket[] = {"bridge", "--clock", "firmware"};
    Check(Throws([&] { blucy::ParseBridgeOptions(3, noSocket, flags); }), "socket required");
    const char *badClock[] = {"bridge", "--socket", "/s", "--clock", "wall"};
    Check(Throws([&] { blucy::ParseBridgeOptions(5, badClock, flags); }), "unknown clock rejected");
    const char *badFlag[] = {"bridge", "--socket", "/s", "--with-z"};
    Check(Throws([&] { blucy::ParseBridgeOptions(4, badFlag, flags); }), "unknown flag rejected");
    const char *badRange[] = {"bridge", "--socket", "/s", "--min-rate", "1.2"};
    Check(Throws([&] { blucy::ParseBridgeOptions(5, badRange, flags); }), "min above max rejected");
    Check(blucy::BridgeUsage("b", flags).find("[--with-x] [--with-y]") != std::string::npos,
          "usage lists the flags");
  }

  std::cout << "firmware_clock tests passed\n";
  return 0;
}
