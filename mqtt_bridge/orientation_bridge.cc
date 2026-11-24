#include "orientation_message.hh"
#include "firmware_clock.hh"

#include <ignition/transport/Node.hh>
#include <mosquitto.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

namespace
{
constexpr char kGazeboTopic[] = "/blucy/sensors/imu";
constexpr char kMicrostrainTopic[] = "/blucy/sensors/microstrain/imu";
constexpr std::array<const char *, 3> kTopics{"ib_ins/roll", "ib_ins/pitch", "ib_ins/heading"};
constexpr std::array<const char *, 3> kGyroTopics{"us_imu/scaledGyroX", "us_imu/scaledGyroY", "us_imu/scaledGyroZ"};
volatile std::sig_atomic_t interrupted = 0;
void HandleSignal(int) { interrupted = 1; }

class OrientationBridge
{
public:
  OrientationBridge(blucy::FirmwareClock &clock, const std::string &socket, bool withMicrostrain)
      : clock(clock), withMicrostrain(withMicrostrain)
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
    int result = mosquitto_connect(client.get(), socket.c_str(), 0, 60);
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

  ~OrientationBridge()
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

  void WaitForConnection()
  {
    std::unique_lock<std::mutex> lock(mutex);
    if (!condition.wait_for(lock, std::chrono::seconds(5),
                            [this] { return connected || !error.empty(); }))
      throw std::runtime_error("MQTT broker did not acknowledge the connection");
    if (!error.empty())
      throw std::runtime_error(error);
    lastMessage = std::chrono::steady_clock::now();
    lastGyroMessage = lastMessage;
  }

  void OnImu(const ignition::msgs::IMU &imu)
  {
    std::array<std::string, 3> payloads;
    try
    {
      payloads = blucy::OrientationToPayloads(imu);
    }
    catch (const std::invalid_argument &problem)
    {
      Fail(std::string("Invalid IMU message: ") + problem.what());
      return;
    }
    if (!Restamp(payloads.data(), payloads.size(), imu.header(), lastMessage))
      return;
    if (!Publish(kTopics, payloads))
      return;
    std::lock_guard<std::mutex> lock(mutex);
    lastMessage = std::chrono::steady_clock::now();
  }

  void OnGyro(const ignition::msgs::IMU &imu)
  {
    std::array<std::string, 3> payloads;
    try { payloads = blucy::GyroToPayloads(imu); }
    catch (const std::invalid_argument &problem)
    {
      Fail(std::string("Invalid MicroStrain IMU message: ") + problem.what());
      return;
    }
    if (!Restamp(payloads.data(), payloads.size(), imu.header(), lastGyroMessage))
      return;
    if (!Publish(kGyroTopics, payloads))
      return;
    std::lock_guard<std::mutex> lock(mutex);
    lastGyroMessage = std::chrono::steady_clock::now();
  }

  void CheckStatus()
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!error.empty())
      throw std::runtime_error(error);
    if (clock.HoldWatchdog())
    {
      lastMessage = std::chrono::steady_clock::now();
      lastGyroMessage = std::chrono::steady_clock::now();
    }
    if (std::chrono::steady_clock::now() - lastMessage > std::chrono::seconds(30))
      throw std::runtime_error("No IMU message received for 30 seconds");
    if (withMicrostrain && std::chrono::steady_clock::now() - lastGyroMessage > std::chrono::seconds(30))
      throw std::runtime_error("No MicroStrain IMU message received for 30 seconds");
  }

private:
  bool Publish(const std::array<const char *, 3> &topics,
               const std::array<std::string, 3> &payloads)
  {
    for (std::size_t i = 0; i < payloads.size(); ++i)
    {
      const int result = mosquitto_publish(client.get(), nullptr, topics[i],
          static_cast<int>(payloads[i].size()), payloads[i].data(), 1, false);
      if (result != MOSQ_ERR_SUCCESS)
      {
        Fail(std::string("MQTT publish failed: ") + mosquitto_strerror(result));
        return false;
      }
      std::cout << topics[i] << ' ' << payloads[i] << std::endl;
    }
    return true;
  }

  static void OnConnect(struct mosquitto *mqtt, void *data, int result)
  {
    auto &bridge = *static_cast<OrientationBridge *>(data);
    std::lock_guard<std::mutex> lock(bridge.mutex);
    if (result == 0 && bridge.clock.Enabled() &&
        mosquitto_subscribe(mqtt, nullptr, blucy::kFirmwareClockTopic, 0) != MOSQ_ERR_SUCCESS)
      bridge.error = "MQTT firmware clock subscription failed";
    else if (result == 0)
      bridge.connected = true;
    else
      bridge.error = "MQTT broker rejected connection: " + std::to_string(result);
    bridge.condition.notify_all();
  }

  static void OnDisconnect(struct mosquitto *, void *data, int result)
  {
    auto &bridge = *static_cast<OrientationBridge *>(data);
    std::lock_guard<std::mutex> lock(bridge.mutex);
    bridge.connected = false;
    if (!bridge.stopping)
      bridge.error = std::string("MQTT broker disconnected: ") + mosquitto_strerror(result);
    bridge.condition.notify_all();
  }

  static void OnMessage(struct mosquitto *, void *data, const struct mosquitto_message *message)
  {
    auto &bridge = *static_cast<OrientationBridge *>(data);
    if (message && message->topic && message->payload && message->payloadlen > 0 &&
        std::string(message->topic) == blucy::kFirmwareClockTopic)
      bridge.clock.OnClockPayload(
          std::string(static_cast<const char *>(message->payload), message->payloadlen));
  }

  // Restamps payloads with the firmware clock (firmware mode). Returns false
  // if the sample is held back or invalid; the no-data watchdog still counts
  // the sample as received.
  template <typename... Last>
  bool Restamp(std::string *payloads, std::size_t count, const ignition::msgs::Header &header,
               Last &...last)
  {
    try
    {
      if (clock.Apply(payloads, count, header))
        return true;
    }
    catch (const std::invalid_argument &problem)
    {
      Fail(std::string("Firmware clock restamp failed: ") + problem.what());
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex);
    ((last = std::chrono::steady_clock::now()), ...);
    return false;
  }

  void Fail(const std::string &message)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (error.empty())
      error = message;
    condition.notify_all();
  }

  blucy::FirmwareClock &clock;
  std::unique_ptr<struct mosquitto, decltype(&mosquitto_destroy)> client{nullptr, mosquitto_destroy};
  std::mutex mutex;
  std::condition_variable condition;
  std::chrono::steady_clock::time_point lastMessage;
  std::chrono::steady_clock::time_point lastGyroMessage;
  std::string error;
  bool connected = false;
  bool stopping = false;
  const bool withMicrostrain;
};
}

int main(int argc, char **argv)
{
  blucy::BridgeOptions options;
  try { options = blucy::ParseBridgeOptions(argc, argv, "--with-microstrain"); }
  catch (const std::invalid_argument &problem)
  {
    std::cerr << problem.what() << '\n' << blucy::BridgeUsage(argv[0], "--with-microstrain");
    return 2;
  }
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);
  try
  {
    blucy::FirmwareClock clock(options.clockMode, options.minRate, options.maxRate, "orientation bridge");
    OrientationBridge bridge(clock, options.socket, options.flag);
    bridge.WaitForConnection();
    ignition::transport::Node node;
    if (!node.Subscribe(kGazeboTopic, &OrientationBridge::OnImu, &bridge))
      throw std::runtime_error("Failed to subscribe to Gazebo IMU topic");
    if (clock.Enabled() &&
        !node.Subscribe(blucy::kGazeboStatsTopic, &blucy::FirmwareClock::OnStats, &clock))
      throw std::runtime_error("Failed to subscribe to Gazebo world statistics");
    if (options.flag && !node.Subscribe(kMicrostrainTopic, &OrientationBridge::OnGyro, &bridge))
      throw std::runtime_error("Failed to subscribe to Gazebo MicroStrain IMU topic");
    while (!interrupted)
    {
      bridge.CheckStatus();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
  catch (const std::exception &error)
  {
    std::cerr << "Orientation bridge failed: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
