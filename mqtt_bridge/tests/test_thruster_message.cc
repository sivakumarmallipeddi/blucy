#include "thruster_message.hh"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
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

bool Rejected(const std::string &payload)
{
  try { blucy::ParseVelocityReference(payload); return false; }
  catch (const std::invalid_argument &) { return true; }
}

bool RpmRejected(int channel, double value, double scale = 1.0)
{
  try { blucy::VelocityReferenceToRpm(channel, value, scale); return false; }
  catch (const std::invalid_argument &) { return true; }
}

bool TopicRejected(const std::string &topic)
{
  try { blucy::VelocityReferenceChannel(topic); return false; }
  catch (const std::invalid_argument &) { return true; }
}
}

int main()
{
  // Payloads exactly as firmware Variable::toString ("%.8lf %llu %d %.8lf") writes them.
  auto reference = blucy::ParseVelocityReference("-900.00000000 1700000000123 1 0.00000000");
  Check(reference.value == -900.0, "negative value");
  Check(reference.timestamp == 1700000000123ULL, "timestamp");
  Check(reference.std == 0.0, "std");
  reference = blucy::ParseVelocityReference("3000.00000000 0 1 0.50000000");
  Check(reference.value == 3000.0 && reference.timestamp == 0 && reference.std == 0.5,
        "zero timestamp and nonzero std");
  Check(blucy::ParseVelocityReference("12.5 1 1 0").value == 12.5, "short fractional value");
  Check(blucy::ParseVelocityReference("-0.00000000 1 1 0.00000000").value == 0.0, "negative zero");

  for (const char *payload : {
           "", " ", "1", "1 2", "1 2 1", "1 2 1 0 5", "1 2 1 0 ", " 1 2 1 0", "1  2 1 0",
           "1\t2 1 0", "1 2 1 0\n", "1 2 1 0x", "abc 2 1 0", "1x 2 1 0", "1 -2 1 0",
           "1 2.5 1 0", "1 2 1.0 0", "1 2 x 0", "1 2 1 y", "+1 2 1 0",
           "1 99999999999999999999999 1 0", "1 2 99999999999 0"})
    Check(Rejected(payload), payload);
  Check(Rejected(std::string("1 2 1 0\0", 8)), "trailing NUL");
  for (const char *payload : {"nan 1 1 0", "inf 1 1 0", "-inf 1 1 0", "1 1 1 nan", "1 1 1 inf",
                              "1e400 1 1 0"})
    Check(Rejected(payload), payload);
  for (const char *payload : {"100 1 0 0", "100 1 -1 0", "100 1 2 0"})
    Check(Rejected(payload), payload);

  for (int channel = 1; channel <= blucy::kThrusterChannels; ++channel)
  {
    const auto topic = blucy::VelocityReferenceTopic(channel);
    Check(topic == "thrusters/VelocityReference" + std::to_string(channel), "topic name");
    Check(blucy::VelocityReferenceChannel(topic) == channel, "topic round trip");
  }
  for (const char *topic : {"thrusters/VelocityReference0", "thrusters/VelocityReference7",
                            "thrusters/VelocityReference", "thrusters/VelocityReference10",
                            "thrusters/VelocityReference1/x", "thrusters/EnableCommand1",
                            "x/thrusters/VelocityReference1", "thrusters/velocityreference1"})
    Check(TopicRejected(topic), topic);
  Check(blucy::GazeboRpmTopic(3) == "/blucy/thruster3/rpm", "Gazebo topic");
  for (const int bad : {0, 7, -1})
  {
    bool threw = false;
    try { blucy::GazeboRpmTopic(bad); } catch (const std::invalid_argument &) { threw = true; }
    Check(threw, "invalid Gazebo thruster index");
    threw = false;
    try { blucy::VelocityReferenceTopic(bad); } catch (const std::invalid_argument &) { threw = true; }
    Check(threw, "invalid channel topic");
  }

  // The channel table must map onto six distinct Gazebo thrusters with unit signs.
  std::set<int> thrusters;
  for (const auto &mapping : blucy::kThrusterChannelTable)
  {
    Check(mapping.gazeboThruster >= 1 && mapping.gazeboThruster <= blucy::kThrusterChannels,
          "table thruster index");
    Check(mapping.sign == 1.0 || mapping.sign == -1.0, "table sign");
    Check(std::isfinite(mapping.scale) && mapping.scale > 0, "table scale");
    thrusters.insert(mapping.gazeboThruster);
  }
  Check(thrusters.size() == blucy::kThrusterChannels, "table is a permutation");

  // Conversion follows the table's sign and scale for every channel.
  for (int channel = 1; channel <= blucy::kThrusterChannels; ++channel)
  {
    const auto &mapping = blucy::kThrusterChannelTable[static_cast<std::size_t>(channel - 1)];
    const double expected = mapping.sign * mapping.scale * 1000.0;
    Check(blucy::VelocityReferenceToRpm(channel, 1000.0) == expected, "table sign and scale");
    Check(blucy::VelocityReferenceToRpm(channel, -1000.0) == -expected, "negative command");
    Check(blucy::VelocityReferenceToRpm(channel, 1000.0, 0.5) == expected * 0.5, "extra scale");
    Check(blucy::VelocityReferenceToRpm(channel, 0.0) == 0.0 &&
          !std::signbit(blucy::VelocityReferenceToRpm(channel, -0.4)), "zero has no sign");
  }

  // Measured table (gazebo/test_thruster_directions.py): HR/HL swap onto the physical
  // starboard/port thrusters and every channel is sign-inverted.
  const std::array<std::pair<int, double>, blucy::kThrusterChannels> expectedTable{{
      {2, -1.0}, {1, -1.0}, {3, -1.0}, {4, -1.0}, {5, -1.0}, {6, -1.0}}};
  for (std::size_t i = 0; i < expectedTable.size(); ++i)
  {
    Check(blucy::kThrusterChannelTable[i].gazeboThruster == expectedTable[i].first,
          "measured table thruster");
    Check(blucy::kThrusterChannelTable[i].sign == expectedTable[i].second, "measured table sign");
    Check(blucy::kThrusterChannelTable[i].scale == 1.0, "measured table scale");
  }
  Check(blucy::VelocityReferenceToRpm(3, -900.0) == 900.0, "heave channel inverted");

  // Firmware intent through the table (per-thruster rpm, using ThrustMapping equations
  // with 10 % effort): +fu -> both horizontal thrusters forward (thruster1 negative rpm =
  // forward, thruster2 positive rpm = forward), +fw -> VF/VR positive rpm (down).
  {
    const double fu = 10.0, fw = 10.0;
    const double hl = 30 * fu, hr = -30 * fu, vf = -30 * fw;
    Check(blucy::VelocityReferenceToRpm(2, hl) < 0, "HL forward -> thruster1 negative rpm");
    Check(blucy::VelocityReferenceToRpm(1, hr) > 0, "HR forward -> thruster2 positive rpm");
    Check(blucy::VelocityReferenceToRpm(3, vf) > 0 && blucy::VelocityReferenceToRpm(4, vf) > 0,
          "+fw -> vertical thrusters down (positive rpm)");
  }

  // Full pipeline on exact firmware strings.
  auto Pipeline = [](int channel, const char *payload) {
    return blucy::VelocityReferenceToRpm(channel, blucy::ParseVelocityReference(payload).value);
  };
  Check(Pipeline(1, "-0.00000000 0 1 0.00000000") == 0.0 &&
        !std::signbit(Pipeline(1, "-0.00000000 0 1 0.00000000")), "pipeline negative zero");
  Check(Pipeline(3, "4499.99999999 1700000000123 1 0.00000000") == -3000.0, "pipeline saturation");
  Check(Pipeline(5, "-1234.56789012 1700000000123 1 0.00000000") == 1234.0, "pipeline truncation");
  {
    bool threw = false;
    try { Pipeline(1, "4500.00000000 1 1 0.00000000"); } catch (const std::invalid_argument &) { threw = true; }
    Check(threw, "pipeline driver range");
    threw = false;
    try { Pipeline(1, "-nan 1 1 0.00000000"); } catch (const std::invalid_argument &) { threw = true; }
    Check(threw, "pipeline NaN (firmware sat() passes NaN)");
  }

  // Truncation toward zero, as sscanf("%d") in the real driver (channel 1 has sign -1).
  Check(blucy::VelocityReferenceToRpm(1, 123.99) == -123.0, "positive truncation");
  Check(blucy::VelocityReferenceToRpm(1, -123.99) == 123.0, "negative truncation");
  Check(blucy::VelocityReferenceToRpm(1, 0.999) == 0.0, "small value truncates to zero");

  // Saturation at the plugin rpm limit.
  Check(blucy::VelocityReferenceToRpm(1, 3000.0) == -3000.0, "upper limit");
  Check(blucy::VelocityReferenceToRpm(1, -3000.0) == 3000.0, "lower limit");
  Check(blucy::VelocityReferenceToRpm(1, 4000.0) == -3000.0, "positive saturation");
  Check(blucy::VelocityReferenceToRpm(1, -4500.0) == 3000.0, "negative saturation");
  Check(blucy::VelocityReferenceToRpm(1, 2000.0, 2.0) == -3000.0, "saturation after scale");
  Check(blucy::VelocityReferenceToRpm(1, 4499.9) == -3000.0, "driver upper bound truncated");
  Check(blucy::VelocityReferenceToRpm(1, -4500.9) == 3000.0, "driver lower bound truncated");

  // References the real driver ignores are rejected.
  Check(RpmRejected(1, 4500.0), "above driver range");
  Check(RpmRejected(1, -4501.0), "below driver range");
  Check(RpmRejected(1, 1e300), "huge value");
  Check(RpmRejected(1, std::nan("")), "NaN value");
  Check(RpmRejected(1, INFINITY), "infinite value");
  Check(RpmRejected(0, 100.0), "channel zero");
  Check(RpmRejected(7, 100.0), "channel seven");
  Check(RpmRejected(1, 100.0, 0.0), "zero scale");
  Check(RpmRejected(1, 100.0, -1.0), "negative scale");
  Check(RpmRejected(1, 100.0, std::nan("")), "NaN scale");
  Check(RpmRejected(1, 100.0, INFINITY), "infinite scale");

  // Watchdog state machine with injected time.
  {
    using namespace std::chrono_literals;
    using Clock = blucy::ThrusterWatchdog::Clock;
    const Clock::time_point t0{};
    blucy::ThrusterWatchdog watchdog(0.5s);
    auto allZero = [](const blucy::ThrusterWatchdog::TickResult &r) {
      for (bool z : r.zero) if (!z) return false;
      return true;
    };
    auto noneExpired = [](const blucy::ThrusterWatchdog::TickResult &r) {
      for (bool e : r.expired) if (e) return false;
      return true;
    };
    // Never-commanded channels are zeroed on every tick, without "expired".
    auto tick = watchdog.Tick(t0);
    Check(allZero(tick) && noneExpired(tick), "startup zeros every tick");
    Check(allZero(watchdog.Tick(t0 + 10s)), "never-commanded channels stay zeroed");

    Check(watchdog.Accept(3, 900.0, t0), "first accept is a change");
    Check(!watchdog.Accept(3, 900.0, t0 + 100ms), "same value is not a change");
    Check(watchdog.Accept(3, 800.0, t0 + 200ms), "new value is a change");
    tick = watchdog.Tick(t0 + 600ms);
    Check(!tick.zero[2] && tick.zero[0] && noneExpired(tick), "commanded channel not zeroed");
    Check(watchdog.HeldRpm(3) == 800.0, "held rpm");

    // Rejected payloads keep the channel alive and hold the last rpm; log once.
    Check(watchdog.Reject(3, t0 + 650ms), "first rejection logged");
    Check(!watchdog.Reject(3, t0 + 1000ms), "second rejection not logged");
    tick = watchdog.Tick(t0 + 1400ms);
    Check(!tick.zero[2] && !tick.expired[2], "rejections keep channel alive");
    Check(watchdog.HeldRpm(3) == 800.0, "rpm held across rejections");
    watchdog.Accept(3, 800.0, t0 + 1450ms);
    Check(watchdog.Reject(3, t0 + 1460ms), "rejection logged again after a valid command");

    // Silence beyond the timeout expires once, then the channel is zeroed every tick.
    tick = watchdog.Tick(t0 + 1961ms);
    Check(tick.expired[2] && tick.zero[2], "silent channel expires");
    Check(!watchdog.HeldRpm(3), "expired channel holds nothing");
    tick = watchdog.Tick(t0 + 2100ms);
    Check(!tick.expired[2] && tick.zero[2], "expiry reported once, zeros continue");

    // Rejections alone never produce a held command.
    watchdog.Reject(5, t0 + 2200ms);
    Check(watchdog.Tick(t0 + 2300ms).zero[4], "rejected-only channel stays zero");

    // Disconnect resets everything.
    watchdog.Accept(1, 100.0, t0 + 2400ms);
    watchdog.Reset();
    tick = watchdog.Tick(t0 + 2410ms);
    Check(allZero(tick) && noneExpired(tick), "reset zeroes all channels");

    bool threw = false;
    try { watchdog.Accept(7, 1.0, t0); } catch (const std::invalid_argument &) { threw = true; }
    Check(threw, "watchdog rejects invalid channel");
    threw = false;
    try { blucy::ThrusterWatchdog bad(0s); } catch (const std::invalid_argument &) { threw = true; }
    Check(threw, "watchdog rejects zero timeout");
  }

  // Command-line parsing.
  {
    using Args = std::vector<std::string>;
    auto options = blucy::ParseThrusterBridgeArgs({"--socket", "/tmp/s"});
    Check(options && options->socket == "/tmp/s" && options->timeoutSeconds == 0.5 &&
          options->scale == 1.0 && !options->verbose && !options->help, "defaults");
    options = blucy::ParseThrusterBridgeArgs(
        {"--timeout", "0.3", "--verbose", "--scale", "2.5", "--socket", "s"});
    Check(options && options->timeoutSeconds == 0.3 && options->scale == 2.5 && options->verbose,
          "all options");
    options = blucy::ParseThrusterBridgeArgs({"--help"});
    Check(options && options->help, "help");
    for (const Args &bad : std::vector<Args>{
             {}, {"--socket"}, {"--socket", ""}, {"--timeout", "1"}, {"--socket", "s", "--timeout"},
             {"--socket", "s", "--timeout", "0.05"}, {"--socket", "s", "--timeout", "0.29"},
             {"--socket", "s", "--timeout", "nan"}, {"--socket", "s", "--timeout", "inf"},
             {"--socket", "s", "--timeout", "1x"}, {"--socket", "s", "--scale", "0"},
             {"--socket", "s", "--scale", "-1"}, {"--socket", "s", "--socket", "t"},
             {"--socket", "s", "--timeout", "1", "--timeout", "2"},
             {"--socket", "s", "--verbose", "--verbose"}, {"--socket", "s", "--bogus", "1"},
             {"--socket", "s", "--help"}})
      Check(!blucy::ParseThrusterBridgeArgs(bad), "invalid arguments rejected");
    Check(blucy::ThrusterBridgeUsage("tb").find("--socket") != std::string::npos, "usage text");
    options = blucy::ParseThrusterBridgeArgs({"--socket", "s"});
    Check(options && !options->ignorePower, "power is followed by default");
    options = blucy::ParseThrusterBridgeArgs({"--ignore-power", "--socket", "s"});
    Check(options && options->ignorePower, "--ignore-power");
    Check(!blucy::ParseThrusterBridgeArgs({"--socket", "s", "--ignore-power", "--ignore-power"}),
          "--ignore-power only once");
  }

  // Thruster power status (topics.cfg: channel N -> ana_dig_io/DI0(N-1)).
  {
    const std::array<const char *, blucy::kThrusterChannels> expectedTopics{
        "ana_dig_io/DI00", "ana_dig_io/DI01", "ana_dig_io/DI02",
        "ana_dig_io/DI03", "ana_dig_io/DI04", "ana_dig_io/DI05"};
    for (int channel = 1; channel <= blucy::kThrusterChannels; ++channel)
    {
      const auto topic = blucy::PowerStatusTopic(channel);
      Check(topic == expectedTopics[static_cast<std::size_t>(channel - 1)], "power topic name");
      Check(blucy::PowerStatusChannel(topic) == channel, "power topic round trip");
    }
    for (const std::string topic : {"ana_dig_io/DI06", "ana_dig_io/DI08", "ana_dig_io/DO00",
                                    "ana_dig_io/DI0", "ana_dig_io/DI000", "ana_dig_io/DI10"})
    {
      bool threw = false;
      try { blucy::PowerStatusChannel(topic); } catch (const std::invalid_argument &) { threw = true; }
      Check(threw, "not a thruster power topic");
    }
    // Payloads as mqtt_ana_dig_io publishes them (seen in the simulation and in log009).
    Check(blucy::ParsePowerStatus("1 1176585 1"), "power on");
    Check(!blucy::ParsePowerStatus("0 26227 1"), "power off");
    for (const std::string bad : {"", "1", "1 2", "2 5 1", "-1 5 1", "1 5 0", "1 5 1 0",
                                  "1.0 5 1", "x 5 1", "1  5 1", " 1 5 1"})
    {
      bool threw = false;
      try { blucy::ParsePowerStatus(bad); } catch (const std::invalid_argument &) { threw = true; }
      Check(threw, "invalid power status rejected");
    }
  }
  return 0;
}
