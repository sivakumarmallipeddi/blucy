// One bridge for all Gazebo sensors: Gazebo Transport -> MQTT.
//
// Each sensor is switched on with an option and keeps its own conversion
// (the *_message.cc files, unit-tested in tests/). The MQTT connection, the
// firmware clock gate, restamping, the no-data watchdogs and shutdown are
// shared. Thruster commands stay in the separate thruster_bridge, so a
// problem here can never leave the thrusters running.

#include "altimeter_message.hh"
#include "dvl_message.hh"
#include "firmware_clock.hh"
#include "mini_svs_message.hh"
#include "orientation_message.hh"

#include <ignition/transport/Node.hh>
#include <mosquitto.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
volatile std::sig_atomic_t interrupted = 0;
void HandleSignal(int) { interrupted = 1; }

using Clock = std::chrono::steady_clock;
constexpr auto kNoDataLimit = std::chrono::seconds(30);

const std::vector<std::string> kSensorFlags{
    "--orientation", "--microstrain", "--altimeter", "--mini-svs", "--mini-ct", "--dvl"};

class SensorBridge
{
public:
  SensorBridge(blucy::FirmwareClock &clock, const std::string &socket) : clock(clock)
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

  ~SensorBridge()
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

  // A sensor whose silence for 30 s is an error, e.g. "IMU message".
  std::size_t Watch(const std::string &what)
  {
    std::lock_guard<std::mutex> lock(mutex);
    watches.push_back({what, Clock::now()});
    return watches.size() - 1;
  }

  void WaitForConnection()
  {
    std::unique_lock<std::mutex> lock(mutex);
    if (!condition.wait_for(lock, std::chrono::seconds(5),
                            [this] { return connected || !error.empty(); }))
      throw std::runtime_error("MQTT broker did not acknowledge the connection");
    if (!error.empty())
      throw std::runtime_error(error);
    for (auto &watch : watches)
      watch.last = Clock::now();
  }

  // Restamps (firmware clock mode) and publishes one sample's payloads.
  // A held-back sample still counts as received for the watchdog.
  void Publish(const std::vector<const char *> &topics, std::vector<std::string> payloads,
               const ignition::msgs::Header &header, std::size_t watch)
  {
    try
    {
      if (!clock.Apply(payloads.data(), payloads.size(), header))
      {
        Received(watch);
        return;
      }
    }
    catch (const std::invalid_argument &problem)
    {
      Fail(std::string("Firmware clock restamp failed: ") + problem.what());
      return;
    }
    for (std::size_t i = 0; i < topics.size(); ++i)
    {
      const int result = mosquitto_publish(client.get(), nullptr, topics[i],
          static_cast<int>(payloads[i].size()), payloads[i].data(), 1, false);
      if (result != MOSQ_ERR_SUCCESS)
      {
        Fail(std::string("MQTT publish failed: ") + mosquitto_strerror(result));
        return;
      }
    }
    {
      std::lock_guard<std::mutex> lock(outputMutex);
      for (std::size_t i = 0; i < topics.size(); ++i)
        std::cout << topics[i] << ' ' << payloads[i] << '\n';
      std::cout.flush();
    }
    Received(watch);
  }

  void Fail(const std::string &message)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (error.empty())
      error = message;
    condition.notify_all();
  }

  void CheckStatus()
  {
    const bool paused = clock.HoldWatchdog();
    std::lock_guard<std::mutex> lock(mutex);
    if (!error.empty())
      throw std::runtime_error(error);
    const auto now = Clock::now();
    for (auto &watch : watches)
    {
      if (paused)
        watch.last = now;  // sensors are silent while Gazebo is paused
      if (now - watch.last > kNoDataLimit)
        throw std::runtime_error("No " + watch.what + " received for 30 seconds");
    }
  }

private:
  struct WatchState
  {
    std::string what;
    Clock::time_point last;
  };

  void Received(std::size_t watch)
  {
    std::lock_guard<std::mutex> lock(mutex);
    watches[watch].last = Clock::now();
  }

  static void OnConnect(struct mosquitto *mqtt, void *data, int result)
  {
    auto &bridge = *static_cast<SensorBridge *>(data);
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
    auto &bridge = *static_cast<SensorBridge *>(data);
    std::lock_guard<std::mutex> lock(bridge.mutex);
    bridge.connected = false;
    if (!bridge.stopping)
      bridge.error = std::string("MQTT broker disconnected: ") + mosquitto_strerror(result);
    bridge.condition.notify_all();
  }

  static void OnMessage(struct mosquitto *, void *data, const struct mosquitto_message *message)
  {
    auto &bridge = *static_cast<SensorBridge *>(data);
    if (message && message->topic && message->payload && message->payloadlen > 0 &&
        std::string(message->topic) == blucy::kFirmwareClockTopic)
      bridge.clock.OnClockPayload(
          std::string(static_cast<const char *>(message->payload), message->payloadlen));
  }

  blucy::FirmwareClock &clock;
  std::unique_ptr<struct mosquitto, decltype(&mosquitto_destroy)> client{nullptr, mosquitto_destroy};
  std::mutex mutex, outputMutex;
  std::condition_variable condition;
  std::vector<WatchState> watches;
  std::string error;
  bool connected = false;
  bool stopping = false;
};

// Converts one Gazebo message with `convert`; an invalid message stops the bridge.
template <typename Message, typename Convert>
std::function<void(const Message &)> Sensor(SensorBridge &bridge, std::size_t watch,
                                            std::vector<const char *> topics,
                                            const std::string &invalid, Convert convert)
{
  return [&bridge, watch, topics, invalid, convert](const Message &message) {
    std::vector<std::string> payloads;
    try { payloads = convert(message); }
    catch (const std::invalid_argument &problem)
    {
      bridge.Fail(invalid + ": " + problem.what());
      return;
    }
    bridge.Publish(topics, std::move(payloads), message.header(), watch);
  };
}

template <std::size_t N>
std::vector<std::string> List(const std::array<std::string, N> &values)
{
  return {values.begin(), values.end()};
}
}

int main(int argc, char **argv)
{
  blucy::BridgeOptions options;
  try
  {
    options = blucy::ParseBridgeOptions(argc, argv, kSensorFlags);
    bool any = false;
    for (const auto &flag : kSensorFlags)
      any = any || options.Has(flag);
    if (!any)
      throw std::invalid_argument("Choose at least one sensor");
    if (options.Has("--mini-ct") && !options.Has("--mini-svs"))
      throw std::invalid_argument("--mini-ct needs --mini-svs (its values are sent with each depth sample)");
  }
  catch (const std::invalid_argument &problem)
  {
    std::cerr << problem.what() << '\n'
              << blucy::BridgeUsage(argv[0], kSensorFlags)
              << "  Sensors: --orientation  FOG IMU -> ib_ins/roll, pitch, heading\n"
                 "           --microstrain  MicroStrain IMU -> us_imu/scaledGyroX, Y, Z\n"
                 "           --altimeter    -> pa200/range\n"
                 "           --mini-svs     depth -> miniSVS/pressure, soundSpeed\n"
                 "           --mini-ct      fixed miniCT/temperature, conductivity (with --mini-svs)\n"
                 "           --dvl          -> sensors/DVL/surge, sway\n";
    return 2;
  }
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);
  try
  {
    blucy::FirmwareClock clock(options.clockMode, options.minRate, options.maxRate, "sensor bridge");
    SensorBridge bridge(clock, options.socket);
    const auto watch = [&](const char *flag, const char *what) {
      return options.Has(flag) ? bridge.Watch(what) : 0;
    };
    const auto orientationWatch = watch("--orientation", "IMU message");
    const auto microstrainWatch = watch("--microstrain", "MicroStrain IMU message");
    const auto altimeterWatch = watch("--altimeter", "altimeter scan");
    const auto depthWatch = watch("--mini-svs", "depth message");
    const auto dvlWatch = watch("--dvl", "DVL message");
    bridge.WaitForConnection();

    ignition::transport::Node node;
    // The firmware clock gate needs Gazebo's world statistics (pause and speed).
    if (clock.Enabled() &&
        !node.Subscribe(blucy::kGazeboStatsTopic, &blucy::FirmwareClock::OnStats, &clock))
      throw std::runtime_error("Failed to subscribe to Gazebo world statistics");
    const auto subscribe = [&](bool wanted, const char *topic, auto callback) {
      if (wanted && !node.Subscribe(topic, callback))
        throw std::runtime_error(std::string("Failed to subscribe to Gazebo topic ") + topic);
    };
    subscribe(options.Has("--orientation"), "/blucy/sensors/imu",
              Sensor<ignition::msgs::IMU>(bridge, orientationWatch,
                  {"ib_ins/roll", "ib_ins/pitch", "ib_ins/heading"}, "Invalid IMU message",
                  [](const ignition::msgs::IMU &imu) { return List(blucy::OrientationToPayloads(imu)); }));
    subscribe(options.Has("--microstrain"), "/blucy/sensors/microstrain/imu",
              Sensor<ignition::msgs::IMU>(bridge, microstrainWatch,
                  {"us_imu/scaledGyroX", "us_imu/scaledGyroY", "us_imu/scaledGyroZ"},
                  "Invalid MicroStrain IMU message",
                  [](const ignition::msgs::IMU &imu) { return List(blucy::GyroToPayloads(imu)); }));
    subscribe(options.Has("--altimeter"), "/blucy/sensors/altimeter",
              Sensor<ignition::msgs::LaserScan>(bridge, altimeterWatch, {"pa200/range"},
                  "Invalid altimeter scan",
                  [](const ignition::msgs::LaserScan &scan) {
                    return std::vector<std::string>{blucy::ScanToPayload(scan)};
                  }));
    const bool withMiniCt = options.Has("--mini-ct");
    std::vector<const char *> depthTopics{"miniSVS/pressure", "miniSVS/soundSpeed"};
    if (withMiniCt)
      depthTopics.insert(depthTopics.end(), {"miniCT/temperature", "miniCT/conductivity"});
    // miniSVS and miniCT payloads are restamped together, so both carry the same timestamp.
    subscribe(options.Has("--mini-svs"), "/blucy/sensors/depth",
              Sensor<ignition::msgs::Double>(bridge, depthWatch, depthTopics, "Invalid depth message",
                  [withMiniCt](const ignition::msgs::Double &depth) {
                    auto payloads = List(blucy::DepthToMiniSvsPayloads(depth));
                    if (withMiniCt)
                      for (const auto &payload : blucy::MiniCtPayloads(depth.header()))
                        payloads.push_back(payload);
                    return payloads;
                  }));
    subscribe(options.Has("--dvl"), "/blucy/sensors/dvl",
              Sensor<ignition::msgs::Param>(bridge, dvlWatch,
                  {"sensors/DVL/surge", "sensors/DVL/sway"}, "Invalid DVL message",
                  [](const ignition::msgs::Param &dvl) { return List(blucy::DvlToPayloads(dvl)); }));

    while (!interrupted)
    {
      bridge.CheckStatus();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
  catch (const std::exception &problem)
  {
    std::cerr << "Sensor bridge failed: " << problem.what() << '\n';
    return 1;
  }
  return 0;
}
