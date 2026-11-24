#include "clock_probe_guard.hh"
#include "orientation_message.hh"
#include "sensor_timestamp.hh"

#include <ignition/msgs/world_stats.pb.h>
#include <ignition/transport/Node.hh>
#include <mosquitto.h>

#include <array>
#include <charconv>
#include <chrono>
#include <csignal>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

namespace
{
using Steady = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;
// Keep in step with the container lifetime in run_clock_orientation_probe.sh.
constexpr auto kReadyTimeout = std::chrono::seconds(30);
constexpr auto kPassDuration = std::chrono::seconds(8);
void HandleSignal(int) { interrupted = 1; }

std::uint64_t ParseClock(const mosquitto_message &message)
{
  if (message.retain || message.payloadlen <= 0 || !message.payload)
    throw std::runtime_error("Retained or empty firmware clock message");
  std::istringstream input(std::string(static_cast<const char *>(message.payload), message.payloadlen));
  std::string value, stamp, valid, extra;
  if (!(input >> value >> stamp >> valid) || (input >> extra))
    throw std::runtime_error("Malformed firmware clock payload");
  std::uint64_t result = 0;
  const auto parsed = std::from_chars(value.data(), value.data() + value.size(), result);
  if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
      stamp != "0" || valid != "0")
    throw std::runtime_error("Unexpected firmware clock payload");
  return result;
}

class Probe
{
public:
  Probe(const std::string &socket, double minRate, double maxRate) : guard(minRate, maxRate)
  {
    if (mosquitto_lib_init() != MOSQ_ERR_SUCCESS)
      throw std::runtime_error("Failed to initialize Mosquitto");
    client.reset(mosquitto_new(nullptr, true, this));
    if (!client)
      throw std::runtime_error("Failed to create MQTT client");
    mosquitto_connect_callback_set(client.get(), OnConnect);
    mosquitto_disconnect_callback_set(client.get(), OnDisconnect);
    mosquitto_subscribe_callback_set(client.get(), OnSubscribe);
    mosquitto_message_callback_set(client.get(), OnMessage);
    int result = mosquitto_connect(client.get(), socket.c_str(), 0, 5);
    if (result == MOSQ_ERR_SUCCESS)
      result = mosquitto_loop_start(client.get());
    if (result != MOSQ_ERR_SUCCESS)
      throw std::runtime_error(std::string("MQTT connection failed: ") + mosquitto_strerror(result));
  }

  ~Probe()
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      stopping = true;
    }
    mosquitto_disconnect(client.get());
    mosquitto_loop_stop(client.get(), false);
    client.reset();
    mosquitto_lib_cleanup();
  }

  void Stats(const ignition::msgs::WorldStatistics &stats)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!error.empty()) return;
    try
    {
      if (!stats.has_sim_time())
        throw std::runtime_error("Gazebo statistics have no simulation time");
      ignition::msgs::Header header;
      *header.mutable_stamp() = stats.sim_time();
      guard.Stats(blucy::SimulationMilliseconds(header), stats.paused(), Steady::now());
    }
    catch (const std::exception &problem) { error = problem.what(); }
  }

  void Imu(const ignition::msgs::IMU &imu)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!error.empty()) return;
    try
    {
      const auto now = Steady::now();
      guard.Check(now);
      lastImu = now;
      haveImu = true;
      if (!subscribed || !guard.Ready())
        return;
      if (!imu.has_header())
        throw std::runtime_error("IMU message has no timestamp");
      const auto simulationMs = blucy::SimulationMilliseconds(imu.header());
      guard.CheckSensorTime(simulationMs);
      if (haveSensorTime && simulationMs < lastSensorTime)
        throw std::runtime_error("IMU simulation timestamp moved backwards");
      lastSensorTime = simulationMs;
      haveSensorTime = true;
      const auto timestamp = guard.Timestamp();
      const auto payloads = blucy::OrientationToPayloads(imu, timestamp);
      constexpr std::array<const char *, 3> topics{
          "test/clocked/ib_ins/roll", "test/clocked/ib_ins/pitch", "test/clocked/ib_ins/heading"};
      for (std::size_t i = 0; i < topics.size(); ++i)
      {
        const int result = mosquitto_publish(client.get(), nullptr, topics[i],
            static_cast<int>(payloads[i].size()), payloads[i].data(), 1, false);
        if (result != MOSQ_ERR_SUCCESS)
          throw std::runtime_error(std::string("MQTT publish failed: ") + mosquitto_strerror(result));
      }
      if (published++ == 0)
      {
        guard.MarkPublishing();
        std::cout << "First output: " << topics[0] << ' ' << payloads[0]
                  << " (Gazebo sample " << simulationMs
                  << " ms, clock age " << guard.ClockAgeMs(now)
                  << " ms, measured speed " << guard.Rate() << ")\n" << std::flush;
      }
    }
    catch (const std::exception &problem) { error = problem.what(); }
  }

  bool Check()
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!error.empty()) throw std::runtime_error(error);
    const auto now = Steady::now();
    guard.Check(now);
    if (haveImu && now - lastImu > std::chrono::seconds(2))
      throw std::runtime_error("No Gazebo IMU sample for 2 seconds");
    if (now - start > kReadyTimeout && published == 0)
    {
      std::string reason = "Clock, Gazebo statistics, and IMU did not become ready in " +
                           std::to_string(kReadyTimeout.count()) + " seconds";
      if (guard.WaitingForPlay())
        reason += " (Gazebo is paused: start it with -r or press play)";
      else if (guard.Rate() > 0)
        reason += " (latest Gazebo speed " + std::to_string(guard.Rate()) + ")";
      throw std::runtime_error(reason);
    }
    return published > 0;
  }

private:
  static void OnConnect(mosquitto *client, void *data, int result)
  {
    auto &self = *static_cast<Probe *>(data);
    std::lock_guard<std::mutex> lock(self.mutex);
    if (result != 0)
      self.error = "MQTT connection rejected: " + std::to_string(result);
    else if (mosquitto_subscribe(client, nullptr, "clock/timestamp", 1) != MOSQ_ERR_SUCCESS)
      self.error = "MQTT clock subscription failed";
  }

  static void OnSubscribe(mosquitto *, void *data, int, int count, const int *granted)
  {
    auto &self = *static_cast<Probe *>(data);
    std::lock_guard<std::mutex> lock(self.mutex);
    if (count != 1 || !granted || granted[0] == 128)
      self.error = "MQTT broker rejected clock subscription";
    else
      self.subscribed = true;
  }

  static void OnDisconnect(mosquitto *, void *data, int result)
  {
    auto &self = *static_cast<Probe *>(data);
    std::lock_guard<std::mutex> lock(self.mutex);
    if (!self.stopping)
      self.error = std::string("MQTT disconnected: ") + mosquitto_strerror(result);
  }

  static void OnMessage(mosquitto *, void *data, const mosquitto_message *message)
  {
    auto &self = *static_cast<Probe *>(data);
    std::lock_guard<std::mutex> lock(self.mutex);
    if (!self.error.empty()) return;
    try { self.guard.Clock(ParseClock(*message), Steady::now()); }
    catch (const std::exception &problem) { self.error = problem.what(); }
  }

  std::unique_ptr<mosquitto, decltype(&mosquitto_destroy)> client{nullptr, mosquitto_destroy};
  std::mutex mutex;
  blucy::ClockProbeGuard guard;
  const Steady::time_point start = Steady::now();
  Steady::time_point lastImu{};
  std::uint64_t lastSensorTime = 0;
  std::string error;
  std::size_t published = 0;
  bool stopping = false, subscribed = false, haveImu = false, haveSensorTime = false;
};
}

bool ParseRate(const std::string &text, double &rate)
{
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(), rate);
  return parsed.ec == std::errc{} && parsed.ptr == text.data() + text.size() && rate > 0;
}

int main(int argc, char **argv)
{
  std::string socket;
  double minRate = 0.95, maxRate = 1.05;
  bool usage = false;
  for (int i = 1; i < argc && !usage; i += 2)
  {
    const std::string option = argv[i];
    if (i + 1 >= argc)
      usage = true;
    else if (option == "--socket")
      socket = argv[i + 1];
    else if (option == "--min-rate")
      usage = !ParseRate(argv[i + 1], minRate);
    else if (option == "--max-rate")
      usage = !ParseRate(argv[i + 1], maxRate);
    else
      usage = true;
  }
  if (usage || socket.empty() || maxRate <= minRate)
  {
    std::cerr << "Usage: " << argv[0]
              << " --socket <private-broker-socket> [--min-rate 0.95] [--max-rate 1.05]\n"
                 "Gazebo speed (simulation time / wall time) must stay inside the range.\n";
    return 2;
  }
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);
  try
  {
    Probe probe(socket, minRate, maxRate);
    ignition::transport::Node node;
    if (!node.Subscribe("/world/underwater_world/stats", &Probe::Stats, &probe) ||
        !node.Subscribe("/blucy/sensors/imu", &Probe::Imu, &probe))
      throw std::runtime_error("Failed to subscribe to Gazebo topics");
    Steady::time_point ready;
    bool started = false;
    while (!interrupted)
    {
      if (probe.Check() && !started)
      {
        ready = Steady::now();
        started = true;
      }
      if (started && Steady::now() - ready >= kPassDuration)
      {
        std::cout << "Open-loop clock probe passed for " << kPassDuration.count() << " seconds.\n";
        return 0;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    throw std::runtime_error("Probe interrupted");
  }
  catch (const std::exception &problem)
  {
    std::cerr << "Open-loop clock probe stopped: " << problem.what() << '\n';
    return 1;
  }
}
