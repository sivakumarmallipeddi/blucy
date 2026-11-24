#include "firmware_clock.hh"
#include "sensor_timestamp.hh"

#include <algorithm>
#include <charconv>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace blucy
{
namespace
{
constexpr auto kClockStall = std::chrono::seconds(1);       // clock/dt is about 0.1 s
constexpr auto kStatsStale = std::chrono::milliseconds(1500);
constexpr std::uint64_t kSensorTolerance = 1000;            // ms between sample and statistics

std::vector<std::string> SplitSpaces(const std::string &text)
{
  std::vector<std::string> fields;
  std::size_t start = 0;
  while (start <= text.size())
  {
    const auto end = text.find(' ', start);
    fields.push_back(text.substr(start, end == std::string::npos ? std::string::npos : end - start));
    if (end == std::string::npos)
      break;
    start = end + 1;
  }
  return fields;
}

bool ParseUnsigned(const std::string &text, std::uint64_t &value)
{
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value);
  return !text.empty() && parsed.ec == std::errc{} && parsed.ptr == text.data() + text.size();
}

bool ParsePositive(const std::string &text, double &value)
{
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value);
  return !text.empty() && parsed.ec == std::errc{} && parsed.ptr == text.data() + text.size() &&
         value > 0;
}

std::string FormatRate(double rate)
{
  std::ostringstream stream;
  stream.precision(3);
  stream << rate;
  return stream.str();
}
}

FirmwareClockGate::FirmwareClockGate(double minRate, double maxRate)
    : minRate(minRate), maxRate(maxRate)
{
  if (!(minRate > 0) || !(maxRate > minRate))
    throw std::invalid_argument("Invalid Gazebo speed range");
}

void FirmwareClockGate::Clock(std::uint64_t value, Time now)
{
  if (haveClock && value < clockValue)
    clockAdvanced = false;  // firmware clock restarted: wait for it to advance
  else if (haveClock && value > clockValue)
    clockAdvanced = true;
  if (!haveClock || value != clockValue)
    lastAdvance = now;
  clockValue = value;
  haveClock = true;
}

void FirmwareClockGate::Stats(std::uint64_t simulationMs, bool isPaused, Time now)
{
  lastStats = now;
  paused = isPaused;
  if (paused || (haveStats && simulationMs < lastSimulation))
  {
    // Paused or world reset: measure the speed again from scratch.
    haveStats = rateReady = false;
    lastSimulation = simulationMs;
    return;
  }
  lastSimulation = simulationMs;
  if (!haveStats)
  {
    haveStats = true;
    windowStart = now;
    windowSimulation = simulationMs;
    return;
  }
  const double seconds = std::chrono::duration<double>(now - windowStart).count();
  if (seconds < 1.0)
    return;
  rate = (simulationMs - windowSimulation) / (1000.0 * seconds);
  rateReady = true;
  windowStart = now;
  windowSimulation = simulationMs;
}

std::optional<std::uint64_t> FirmwareClockGate::Stamp(std::uint64_t sensorMs, Time now,
                                                      std::string &reason) const
{
  if (!clockAdvanced)
    reason = "waiting for the firmware clock to advance";
  else if (now - lastAdvance > kClockStall)
    reason = "firmware clock stalled";
  else if (paused)
    reason = "Gazebo is paused";
  else if (lastStats == Time{} || now - lastStats > kStatsStale)
    reason = "no recent Gazebo world statistics";
  else if (!rateReady)
    reason = "measuring Gazebo speed";
  else if (rate < minRate || rate > maxRate)
    reason = "Gazebo speed " + FormatRate(rate) + " outside " + FormatRate(minRate) + "-" +
             FormatRate(maxRate);
  else if ((sensorMs > lastSimulation ? sensorMs - lastSimulation : lastSimulation - sensorMs) >
           kSensorTolerance)
    reason = "sensor time differs from Gazebo statistics by over 1 s";
  else
  {
    reason.clear();
    return clockValue;
  }
  return std::nullopt;
}

std::uint64_t ParseFirmwareClockPayload(const std::string &payload)
{
  const auto fields = SplitSpaces(payload);
  std::uint64_t value = 0;
  if (fields.size() != 3 || !ParseUnsigned(fields[0], value) || fields[1] != "0" || fields[2] != "0")
    throw std::invalid_argument("Unexpected firmware clock payload: " + payload);
  return value;
}

std::string RestampPayload(const std::string &payload, std::uint64_t timestamp)
{
  auto fields = SplitSpaces(payload);
  std::uint64_t old = 0;
  if (fields.size() != 3 || fields[0].empty() || fields[2].empty() || !ParseUnsigned(fields[1], old))
    throw std::invalid_argument("Payload is not 'value timestamp valid': " + payload);
  return fields[0] + ' ' + std::to_string(timestamp) + ' ' + fields[2];
}

FirmwareClock::FirmwareClock(ClockMode mode, double minRate, double maxRate, std::string bridgeName)
    : mode(mode), name(std::move(bridgeName)), gate(minRate, maxRate)
{
}

void FirmwareClock::OnClockPayload(const std::string &payload)
{
  std::uint64_t value = 0;
  try { value = ParseFirmwareClockPayload(payload); }
  catch (const std::invalid_argument &problem)
  {
    std::cerr << name << ": ignored " << problem.what() << '\n';
    return;
  }
  std::lock_guard<std::mutex> lock(mutex);
  gate.Clock(value, std::chrono::steady_clock::now());
}

void FirmwareClock::OnStats(const ignition::msgs::WorldStatistics &stats)
{
  if (!stats.has_sim_time())
    return;
  ignition::msgs::Header header;
  *header.mutable_stamp() = stats.sim_time();
  std::uint64_t simulationMs = 0;
  try { simulationMs = SimulationMilliseconds(header); }
  catch (const std::invalid_argument &) { return; }
  std::lock_guard<std::mutex> lock(mutex);
  gate.Stats(simulationMs, stats.paused(), std::chrono::steady_clock::now());
}

bool FirmwareClock::Apply(std::string *payloads, std::size_t count, const ignition::msgs::Header &header)
{
  if (!Enabled())
    return true;
  const auto sensorMs = SimulationMilliseconds(header);
  std::lock_guard<std::mutex> lock(mutex);
  std::string reason;
  const auto stamp = gate.Stamp(sensorMs, std::chrono::steady_clock::now(), reason);
  if (!stamp)
  {
    ++held;
    Report(false, reason);
    return false;
  }
  for (std::size_t i = 0; i < count; ++i)
    payloads[i] = RestampPayload(payloads[i], *stamp);
  Report(true, "");
  return true;
}

bool FirmwareClock::HoldWatchdog() const
{
  if (!Enabled())
    return false;
  std::lock_guard<std::mutex> lock(mutex);
  return gate.Paused();
}

void FirmwareClock::Report(bool open, const std::string &reason)
{
  if (reported && open == lastOpen && reason == lastReason)
    return;
  if (open)
    std::cerr << name << ": firmware clock timestamps active (Gazebo speed "
              << FormatRate(gate.Rate()) << ")\n";
  else
    std::cerr << name << ": holding samples: " << reason << " (" << held << " held so far)\n";
  reported = true;
  lastOpen = open;
  lastReason = reason;
}

BridgeOptions ParseBridgeOptions(int argc, const char *const *argv,
                                 const std::vector<std::string> &allowedFlags)
{
  BridgeOptions options;
  for (int i = 1; i < argc; ++i)
  {
    const std::string option = argv[i];
    if (std::find(allowedFlags.begin(), allowedFlags.end(), option) != allowedFlags.end())
    {
      options.flags.insert(option);
      continue;
    }
    if (option != "--socket" && option != "--clock" && option != "--min-rate" &&
        option != "--max-rate")
      throw std::invalid_argument("Unknown option " + option);
    if (i + 1 >= argc)
      throw std::invalid_argument("Missing value for " + option);
    const std::string value = argv[++i];
    if (option == "--socket")
      options.socket = value;
    else if (option == "--clock" && value == "simulation")
      options.clockMode = ClockMode::Simulation;
    else if (option == "--clock" && value == "firmware")
      options.clockMode = ClockMode::Firmware;
    else if (option == "--min-rate" && ParsePositive(value, options.minRate))
      continue;
    else if (option == "--max-rate" && ParsePositive(value, options.maxRate))
      continue;
    else
      throw std::invalid_argument("Unknown or invalid option " + option + ' ' + value);
  }
  if (options.socket.empty())
    throw std::invalid_argument("--socket is required");
  if (options.maxRate <= options.minRate)
    throw std::invalid_argument("--max-rate must be above --min-rate");
  return options;
}

std::string BridgeUsage(const char *program, const std::vector<std::string> &allowedFlags)
{
  std::string usage = std::string("Usage: ") + program + " --socket <local-test-broker-socket>";
  for (const auto &flag : allowedFlags)
    usage += " [" + flag + "]";
  usage += " [--clock simulation|firmware] [--min-rate 0.95] [--max-rate 1.05]\n"
           "  --clock firmware stamps payloads with the firmware clock/timestamp and holds\n"
           "  samples back while Gazebo is paused or its speed is outside the rate range.\n";
  return usage;
}
}
