#include "thruster_message.hh"

#include <ignition/msgs/double.pb.h>
#include <ignition/transport/Node.hh>
#include <mosquitto.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

// Locking rule: bridge.mutex is never held across stdout/stderr writes or anything else
// that can block. Log lines are decided under the lock and written after it is
// released, so a blocked stdout/stderr pipe can at worst stall the thread that writes,
// never the watchdog or the shutdown path through the mutex.

namespace
{
constexpr auto kLoopPeriod = std::chrono::milliseconds(50);
constexpr auto kConnectTimeout = std::chrono::seconds(5);
constexpr auto kTeardownTimeout = std::chrono::seconds(2);
volatile std::sig_atomic_t interrupted = 0;
void HandleSignal(int) { interrupted = 1; }

// Publishers for /blucy/thrusterN/rpm, indexed by firmware channel through the table.
class ThrusterOutputs
{
public:
  explicit ThrusterOutputs(ignition::transport::Node &node)
  {
    for (int channel = 1; channel <= blucy::kThrusterChannels; ++channel)
    {
      const auto topic = Topic(channel);
      auto &publisher = publishers[static_cast<std::size_t>(channel - 1)];
      publisher = node.Advertise<ignition::msgs::Double>(topic);
      if (!publisher)
        throw std::runtime_error("Failed to advertise Gazebo topic " + topic);
    }
  }

  // Never writes to stdout/stderr, so it is safe to call under the bridge mutex.
  bool Publish(int channel, double rpm)
  {
    ignition::msgs::Double message;
    message.set_data(rpm);
    return publishers[static_cast<std::size_t>(channel - 1)].Publish(message);
  }

  bool ZeroAll()
  {
    bool ok = true;
    for (int channel = 1; channel <= blucy::kThrusterChannels; ++channel)
      ok = Publish(channel, 0.0) && ok;
    return ok;
  }

  static std::string Topic(int channel)
  {
    return blucy::GazeboRpmTopic(
        blucy::kThrusterChannelTable[static_cast<std::size_t>(channel - 1)].gazeboThruster);
  }

private:
  std::array<ignition::transport::Node::Publisher, blucy::kThrusterChannels> publishers;
};

class ThrusterBridge
{
public:
  ThrusterBridge(const blucy::ThrusterBridgeOptions &options, ThrusterOutputs &outputs)
      : outputs(outputs), watchdog(std::chrono::duration<double>(options.timeoutSeconds)),
        scale(options.scale), verbose(options.verbose)
  {
    if (mosquitto_lib_init() != MOSQ_ERR_SUCCESS)
      throw std::runtime_error("Failed to initialize Mosquitto");
    client.reset(mosquitto_new(nullptr, true, this));
    if (!client)
    {
      mosquitto_lib_cleanup();
      throw std::runtime_error("Failed to create MQTT client");
    }
    mosquitto_connect_callback_set(client.get(), OnConnect);
    mosquitto_disconnect_callback_set(client.get(), OnDisconnect);
    mosquitto_message_callback_set(client.get(), OnMessage);
    int result = mosquitto_connect(client.get(), options.socket.c_str(), 0, 60);
    if (result == MOSQ_ERR_SUCCESS)
      result = mosquitto_loop_start(client.get());
    if (result != MOSQ_ERR_SUCCESS)
    {
      const std::string message = mosquitto_strerror(result);
      client.reset();
      mosquitto_lib_cleanup();
      throw std::runtime_error("MQTT connection or network loop failed: " + message);
    }
  }

  ~ThrusterBridge()
  {
    Stop();
    mosquitto_disconnect(client.get());
    mosquitto_loop_stop(client.get(), false);
    client.reset();
    mosquitto_lib_cleanup();
  }

  // After Stop() no callback publishes to Gazebo any more, so the caller's stop zeros
  // cannot be overridden by a late message.
  void Stop()
  {
    std::lock_guard<std::mutex> lock(mutex);
    stopping = true;
  }

  // Returns false if interrupted by a signal before the broker acknowledged.
  bool WaitForConnection()
  {
    const auto deadline = std::chrono::steady_clock::now() + kConnectTimeout;
    std::unique_lock<std::mutex> lock(mutex);
    while (!connected && error.empty())
    {
      if (interrupted)
        return false;
      if (std::chrono::steady_clock::now() >= deadline)
        throw std::runtime_error("MQTT broker did not acknowledge the connection");
      condition.wait_for(lock, kLoopPeriod);
    }
    if (!error.empty())
      throw std::runtime_error(error);
    return true;
  }

  void CheckStatus()
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!error.empty())
      throw std::runtime_error(error);
  }

  // Expires silent channels and keeps commanding 0 rpm on every channel without a held
  // command (repeated so it also reaches late-discovered subscribers).
  void ServiceWatchdog()
  {
    blucy::ThrusterWatchdog::TickResult tick;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (stopping)
        return;
      tick = watchdog.Tick(std::chrono::steady_clock::now());
      for (int channel = 1; channel <= blucy::kThrusterChannels; ++channel)
        if (tick.zero[static_cast<std::size_t>(channel - 1)])
          outputs.Publish(channel, 0.0);
    }
    for (int channel = 1; channel <= blucy::kThrusterChannels; ++channel)
      if (tick.expired[static_cast<std::size_t>(channel - 1)])
        std::cerr << "Watchdog: no message on " << blucy::VelocityReferenceTopic(channel)
                  << " for " << watchdog.Timeout().count() << " s; commanding 0 rpm on "
                  << ThrusterOutputs::Topic(channel) << '\n';
  }

private:
  static void OnConnect(struct mosquitto *client, void *data, int result)
  {
    auto &bridge = *static_cast<ThrusterBridge *>(data);
    std::string problem;
    if (result != 0)
      problem = "MQTT broker rejected connection: " + std::to_string(result);
    for (int channel = 1; problem.empty() && channel <= blucy::kThrusterChannels; ++channel)
    {
      const auto topic = blucy::VelocityReferenceTopic(channel);
      const int status = mosquitto_subscribe(client, nullptr, topic.c_str(), 1);
      if (status != MOSQ_ERR_SUCCESS)
        problem = "MQTT subscribe to " + topic + " failed: " + mosquitto_strerror(status);
    }
    std::lock_guard<std::mutex> lock(bridge.mutex);
    if (problem.empty())
      bridge.connected = true;
    else if (bridge.error.empty())
      bridge.error = problem;
    bridge.condition.notify_all();
  }

  static void OnDisconnect(struct mosquitto *, void *data, int result)
  {
    auto &bridge = *static_cast<ThrusterBridge *>(data);
    std::lock_guard<std::mutex> lock(bridge.mutex);
    bridge.connected = false;
    bridge.watchdog.Reset();
    if (!bridge.stopping)
    {
      bridge.outputs.ZeroAll();
      if (bridge.error.empty())
        bridge.error = std::string("MQTT broker disconnected: ") + mosquitto_strerror(result);
    }
    bridge.condition.notify_all();
  }

  static void OnMessage(struct mosquitto *, void *data, const struct mosquitto_message *message)
  {
    auto &bridge = *static_cast<ThrusterBridge *>(data);
    const std::string topic = message->topic ? message->topic : "";
    const std::string payload = message->payload
        ? std::string(static_cast<const char *>(message->payload),
                      static_cast<std::size_t>(message->payloadlen))
        : std::string();
    int channel = 0;
    std::optional<double> rpm;
    std::string problem;
    try
    {
      channel = blucy::VelocityReferenceChannel(topic);
      const auto reference = blucy::ParseVelocityReference(payload);
      rpm = blucy::VelocityReferenceToRpm(channel, reference.value, bridge.scale);
    }
    catch (const std::invalid_argument &error)
    {
      problem = error.what();
    }

    bool log = false;
    {
      std::lock_guard<std::mutex> lock(bridge.mutex);
      if (bridge.stopping || !bridge.error.empty())
        return;
      const auto now = std::chrono::steady_clock::now();
      if (rpm)
      {
        log = bridge.watchdog.Accept(channel, *rpm, now) && bridge.verbose;
        bridge.outputs.Publish(channel, *rpm);
      }
      else if (channel != 0)
        log = bridge.watchdog.Reject(channel, now);  // keeps the channel alive, holds rpm
      else
        log = true;  // not one of our topics; cannot happen with exact subscriptions
    }

    if (!log)
      return;
    if (rpm)
      std::cout << ThrusterOutputs::Topic(channel) << ' ' << *rpm << '\n' << std::flush;
    else
      std::cerr << "Ignoring " << topic << " '" << payload << "': " << problem
                << (channel != 0 ? " (holding last command; further rejections on this "
                                   "channel are not logged until a valid command)"
                                 : "")
                << '\n';
  }

  ThrusterOutputs &outputs;
  blucy::ThrusterWatchdog watchdog;
  const double scale;
  const bool verbose;
  std::unique_ptr<struct mosquitto, decltype(&mosquitto_destroy)> client{nullptr, mosquitto_destroy};
  std::mutex mutex;
  std::condition_variable condition;
  std::string error;
  bool connected = false;
  bool stopping = false;
};

// Publishes 0 rpm several times so it is flushed before the node goes away.
void StopThrusters(ThrusterOutputs &outputs)
{
  bool ok = true;
  for (int i = 0; i < 4; ++i)
  {
    ok = outputs.ZeroAll() && ok;
    std::this_thread::sleep_for(kLoopPeriod);
  }
  if (!ok)
    std::cerr << "Failed to publish some stop commands\n";
}
}

int main(int argc, char **argv)
{
  const auto options =
      blucy::ParseThrusterBridgeArgs(std::vector<std::string>(argv + 1, argv + argc));
  if (!options || options->help)
  {
    (options ? std::cout : std::cerr) << blucy::ThrusterBridgeUsage(argv[0]);
    return options ? 0 : 2;
  }
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);
  // std::cerr is tied to std::cout by default, so every stderr write would first flush
  // stdout and block if a --verbose stdout pipe is full. Untie it.
  std::cerr.tie(nullptr);

  ignition::transport::Node node;
  std::unique_ptr<ThrusterOutputs> outputs;
  try
  {
    outputs = std::make_unique<ThrusterOutputs>(node);
  }
  catch (const std::exception &error)
  {
    std::cerr << "Thruster bridge failed: " << error.what() << '\n';
    return 1;
  }
  outputs->ZeroAll();

  int status = 0;
  std::unique_ptr<ThrusterBridge> bridge;
  try
  {
    bridge = std::make_unique<ThrusterBridge>(*options, *outputs);
    if (bridge->WaitForConnection())
    {
      while (!interrupted)
      {
        bridge->CheckStatus();
        bridge->ServiceWatchdog();
        std::this_thread::sleep_for(kLoopPeriod);
      }
    }
  }
  catch (const std::exception &error)
  {
    std::cerr << "Thruster bridge failed: " << error.what() << '\n';
    status = 1;
  }
  // Stop callbacks from publishing, command 0 rpm, then tear down MQTT. The zeros do
  // not depend on the MQTT network thread finishing.
  if (bridge)
    bridge->Stop();
  StopThrusters(*outputs);
  // MQTT teardown joins the network thread. If that thread is stuck in a blocking write
  // (e.g. --verbose into a pipe nobody reads), do not hang: the thrusters are already
  // stopped, so exit without running destructors or flushing stdio.
  auto teardown = std::async(std::launch::async, [&bridge] { bridge.reset(); });
  if (teardown.wait_for(kTeardownTimeout) != std::future_status::ready)
    std::_Exit(status);
  return status;
}
