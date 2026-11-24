#pragma once

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace blucy
{
class ClockProbeGuard
{
public:
  using Time = std::chrono::steady_clock::time_point;

  // Gazebo must run close to real time, because the firmware clock follows
  // wall time. Outside [minRate, maxRate] publishing stops; after 3 seconds
  // outside the range the probe fails.
  explicit ClockProbeGuard(double minRate = 0.95, double maxRate = 1.05)
      : minRate(minRate), maxRate(maxRate)
  {
    if (!(minRate > 0) || !(maxRate > minRate))
      throw std::invalid_argument("Invalid Gazebo speed range");
  }

  void Clock(std::uint64_t value, Time now)
  {
    if (haveClock && value < clockValue)
      throw std::runtime_error("Firmware clock moved backwards");
    if (haveClock && value > clockValue)
      clockAdvanced = true;
    if (!haveClock || value > clockValue)
      lastAdvance = now;
    clockValue = value;
    haveClock = true;
  }

  void Stats(std::uint64_t simulationMs, bool paused, Time now)
  {
    if (paused)
    {
      // Before the first published sample, a paused Gazebo (launched without
      // -r) only delays the start. After that, a pause ends the probe so no
      // sample is ever stamped with a clock that kept running during a pause.
      if (publishing)
        throw std::runtime_error("Gazebo is paused");
      waitingForPlay = true;
      haveStats = rateReady = outOfRange = false;
      lastStats = now;
      return;
    }
    waitingForPlay = false;
    if (haveStats && simulationMs < lastSimulation)
      throw std::runtime_error("Gazebo simulation time moved backwards");
    lastStats = now;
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
    if (rate < minRate || rate > maxRate)
    {
      if (!outOfRange)
      {
        outOfRange = true;
        outOfRangeStart = windowStart;
      }
      if (now - outOfRangeStart >= std::chrono::seconds(3))
        throw std::runtime_error("Gazebo speed stayed outside " + std::to_string(minRate) + "-" +
                                 std::to_string(maxRate) + " for 3 seconds; latest rate " +
                                 std::to_string(rate));
    }
    else
      outOfRange = false;
    windowStart = now;
    windowSimulation = simulationMs;
  }

  void Check(Time now) const
  {
    if (haveClock && now - lastAdvance > std::chrono::seconds(1))
      throw std::runtime_error("Firmware clock has not advanced for 1 second");
    if (haveStats && now - lastStats > std::chrono::milliseconds(1500))
      throw std::runtime_error("No Gazebo world statistics for 1.5 seconds");
  }

  bool Ready() const { return clockAdvanced && rateReady && !outOfRange; }
  void MarkPublishing() { publishing = true; }
  bool WaitingForPlay() const { return waitingForPlay; }
  void CheckSensorTime(std::uint64_t sensorMs) const
  {
    if ((lastSimulation > sensorMs && lastSimulation - sensorMs > 1000) ||
        (sensorMs > lastSimulation && sensorMs - lastSimulation > 1000))
      throw std::runtime_error("IMU simulation timestamp differs from world statistics by over 1 second");
  }
  std::uint64_t Timestamp() const { return clockValue; }
  double Rate() const { return rate; }
  double ClockAgeMs(Time now) const
  {
    return std::chrono::duration<double, std::milli>(now - lastAdvance).count();
  }

private:
  double minRate, maxRate;
  bool haveClock = false, clockAdvanced = false, haveStats = false, rateReady = false,
       outOfRange = false, publishing = false, waitingForPlay = false;
  std::uint64_t clockValue = 0, lastSimulation = 0, windowSimulation = 0;
  Time lastAdvance{}, lastStats{}, windowStart{}, outOfRangeStart{};
  double rate = 0;
};
}
