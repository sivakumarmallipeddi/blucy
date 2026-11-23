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
      throw std::runtime_error("Gazebo is paused");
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
    if (rate < 0.95)
    {
      if (!slow)
      {
        slow = true;
        slowStart = windowStart;
      }
      if (now - slowStart >= std::chrono::seconds(3))
        throw std::runtime_error("Gazebo speed remained below 0.95 for 3 seconds; latest rate " +
                                 std::to_string(rate));
    }
    else
      slow = false;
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

  bool Ready() const { return clockAdvanced && rateReady && !slow; }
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
  bool haveClock = false, clockAdvanced = false, haveStats = false, rateReady = false, slow = false;
  std::uint64_t clockValue = 0, lastSimulation = 0, windowSimulation = 0;
  Time lastAdvance{}, lastStats{}, windowStart{}, slowStart{};
  double rate = 0;
};
}
