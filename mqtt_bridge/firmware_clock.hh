#pragma once

// Optional firmware-clock timestamps for the sensor bridges.
//
// In the default "simulation" mode the bridges stamp MQTT payloads with Gazebo
// simulation milliseconds, exactly as before. In "firmware" mode they stamp
// with the latest firmware `clock/timestamp` instead (the real-time-paced
// design: one firmware clock for every MQTT timestamp). Because that clock
// follows wall time, a sample is published only while it is safe:
//
//   - the firmware clock is advancing,
//   - Gazebo is running (not paused) at a speed inside [minRate, maxRate],
//   - the sample's simulation time matches Gazebo's world statistics.
//
// Otherwise the sample is held back (dropped). Unlike the clock probe, the
// bridges keep running and resume publishing when conditions recover.

#include <ignition/msgs/header.pb.h>
#include <ignition/msgs/world_stats.pb.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace blucy
{
constexpr char kFirmwareClockTopic[] = "clock/timestamp";
constexpr char kGazeboStatsTopic[] = "/world/underwater_world/stats";

enum class ClockMode { Simulation, Firmware };

// Pure decision logic. Not thread-safe; times are passed in for testing.
class FirmwareClockGate
{
public:
  using Time = std::chrono::steady_clock::time_point;

  explicit FirmwareClockGate(double minRate = 0.95, double maxRate = 1.05);

  // A firmware clock value (ms). A smaller value means the firmware clock
  // restarted; publishing waits until it advances again.
  void Clock(std::uint64_t value, Time now);
  // Gazebo world statistics (simulation ms). Measures speed over 1 s windows.
  void Stats(std::uint64_t simulationMs, bool paused, Time now);
  // Firmware timestamp for a sample taken at sensorMs, or nothing (with the
  // reason) if the sample must be held back.
  std::optional<std::uint64_t> Stamp(std::uint64_t sensorMs, Time now, std::string &reason) const;
  bool Paused() const { return paused; }
  double Rate() const { return rate; }

private:
  double minRate, maxRate;
  bool haveClock = false, clockAdvanced = false;
  bool haveStats = false, rateReady = false, paused = false;
  std::uint64_t clockValue = 0, lastSimulation = 0, windowSimulation = 0;
  Time lastAdvance{}, lastStats{}, windowStart{};
  double rate = 0;
};

// Parses a firmware clock payload "<ms> 0 0". Throws std::invalid_argument.
std::uint64_t ParseFirmwareClockPayload(const std::string &payload);

// Replaces the timestamp (second field) of a "value timestamp valid" payload.
// Throws std::invalid_argument if the payload does not have that form.
std::string RestampPayload(const std::string &payload, std::uint64_t timestamp);

// Thread-safe wrapper used by the bridge executables. Logs gate changes to
// stderr once per change.
class FirmwareClock
{
public:
  FirmwareClock(ClockMode mode, double minRate, double maxRate, std::string bridgeName);

  bool Enabled() const { return mode == ClockMode::Firmware; }
  // MQTT thread: a clock/timestamp payload. Malformed payloads are logged and ignored.
  void OnClockPayload(const std::string &payload);
  // Gazebo thread: world statistics.
  void OnStats(const ignition::msgs::WorldStatistics &stats);
  // Restamps the payloads in firmware mode. Returns false if the sample must
  // be held back. In simulation mode returns true and leaves them unchanged.
  bool Apply(std::string *payloads, std::size_t count, const ignition::msgs::Header &header);
  template <std::size_t N>
  bool Apply(std::array<std::string, N> &payloads, const ignition::msgs::Header &header)
  {
    return Apply(payloads.data(), N, header);
  }
  bool Apply(std::string &payload, const ignition::msgs::Header &header)
  {
    return Apply(&payload, 1, header);
  }
  // True while Gazebo is paused in firmware mode: sensors are silent, so the
  // bridges' 30 s no-data watchdog must not count that time.
  bool HoldWatchdog() const;

private:
  void Report(bool open, const std::string &reason);

  ClockMode mode;
  std::string name;
  mutable std::mutex mutex;
  FirmwareClockGate gate;
  bool reported = false, lastOpen = false;
  std::string lastReason;
  std::uint64_t held = 0;
};

struct BridgeOptions
{
  std::string socket;
  std::set<std::string> flags;  // on/off options that were given, e.g. "--altimeter"
  ClockMode clockMode = ClockMode::Simulation;
  double minRate = 0.95, maxRate = 1.05;
  bool Has(const std::string &flag) const { return flags.count(flag) > 0; }
};

// Parses: --socket <path> [any of the allowed on/off flags]
//         [--clock simulation|firmware] [--min-rate R] [--max-rate R].
// Throws std::invalid_argument on bad arguments.
BridgeOptions ParseBridgeOptions(int argc, const char *const *argv,
                                 const std::vector<std::string> &allowedFlags);
std::string BridgeUsage(const char *program, const std::vector<std::string> &allowedFlags);
}
