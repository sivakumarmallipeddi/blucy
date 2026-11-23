#include "altimeter_message.hh"

#include <ignition/transport/Node.hh>
#include <mosquitto.h>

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
constexpr char kGazeboTopic[] = "/blucy/sensors/altimeter";
constexpr char kMqttTopic[] = "pa200/range";
volatile std::sig_atomic_t interrupted = 0;

void HandleSignal(int)
{
  interrupted = 1;
}

std::string MqttError(int code)
{
  return mosquitto_strerror(code);
}

class AltimeterBridge
{
public:
  explicit AltimeterBridge(const std::string &socket)
  {
    if (mosquitto_lib_init() != MOSQ_ERR_SUCCESS)
      throw std::runtime_error("Failed to initialize Mosquitto");
    libraryInitialized = true;
    client.reset(mosquitto_new(nullptr, true, this));
    if (!client)
    {
      mosquitto_lib_cleanup();
      libraryInitialized = false;
      throw std::runtime_error("Failed to create MQTT client");
    }
    mosquitto_connect_callback_set(client.get(), OnConnect);
    mosquitto_disconnect_callback_set(client.get(), OnDisconnect);
    const int result = mosquitto_connect(client.get(), socket.c_str(), 0, 60);
    if (result != MOSQ_ERR_SUCCESS)
    {
      const auto message = MqttError(result);
      client.reset();
      mosquitto_lib_cleanup();
      libraryInitialized = false;
      throw std::runtime_error("MQTT connection failed: " + message);
    }
    const int loopResult = mosquitto_loop_start(client.get());
    if (loopResult != MOSQ_ERR_SUCCESS)
    {
      const auto message = MqttError(loopResult);
      client.reset();
      mosquitto_lib_cleanup();
      libraryInitialized = false;
      throw std::runtime_error("MQTT network loop failed: " + message);
    }
    loopStarted = true;
  }

  ~AltimeterBridge()
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      stopping = true;
    }
    if (loopStarted)
    {
      mosquitto_disconnect(client.get());
      mosquitto_loop_stop(client.get(), false);
    }
    client.reset();
    if (libraryInitialized)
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
    lastScan = std::chrono::steady_clock::now();
  }

  void OnScan(const ignition::msgs::LaserScan &scan)
  {
    std::string payload;
    try
    {
      payload = blucy::ScanToPayload(scan);
    }
    catch (const std::invalid_argument &error)
    {
      Fail(std::string("Invalid altimeter scan: ") + error.what());
      return;
    }

    const int result = mosquitto_publish(client.get(), nullptr, kMqttTopic,
                                         static_cast<int>(payload.size()), payload.data(), 1, false);
    if (result != MOSQ_ERR_SUCCESS)
    {
      Fail("MQTT publish failed: " + MqttError(result));
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      lastScan = std::chrono::steady_clock::now();
    }
    std::cout << kMqttTopic << ' ' << payload << std::endl;
  }

  void CheckStatus()
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!error.empty())
      throw std::runtime_error(error);
    if (std::chrono::steady_clock::now() - lastScan > std::chrono::seconds(30))
      throw std::runtime_error("No altimeter scan received for 30 seconds");
  }

private:
  static void OnConnect(struct mosquitto *, void *data, int result)
  {
    auto &bridge = *static_cast<AltimeterBridge *>(data);
    std::lock_guard<std::mutex> lock(bridge.mutex);
    if (result == 0)
      bridge.connected = true;
    else
      bridge.error = "MQTT broker rejected connection: " + std::to_string(result);
    bridge.condition.notify_all();
  }

  static void OnDisconnect(struct mosquitto *, void *data, int result)
  {
    auto &bridge = *static_cast<AltimeterBridge *>(data);
    std::lock_guard<std::mutex> lock(bridge.mutex);
    bridge.connected = false;
    if (!bridge.stopping)
      bridge.error = "MQTT broker disconnected: " + MqttError(result);
    bridge.condition.notify_all();
  }

  void Fail(const std::string &message)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (error.empty())
      error = message;
    condition.notify_all();
  }

  std::unique_ptr<struct mosquitto, decltype(&mosquitto_destroy)> client{nullptr, mosquitto_destroy};
  std::mutex mutex;
  std::condition_variable condition;
  std::chrono::steady_clock::time_point lastScan;
  std::string error;
  bool libraryInitialized = false;
  bool loopStarted = false;
  bool connected = false;
  bool stopping = false;
};
}

int main(int argc, char **argv)
{
  if (argc != 3 || std::string(argv[1]) != "--socket")
  {
    std::cerr << "Usage: " << argv[0] << " --socket <local-test-broker-socket>\n";
    return 2;
  }
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);

  try
  {
    AltimeterBridge bridge(argv[2]);
    bridge.WaitForConnection();
    ignition::transport::Node node;
    if (!node.Subscribe(kGazeboTopic, &AltimeterBridge::OnScan, &bridge))
      throw std::runtime_error("Failed to subscribe to Gazebo altimeter topic");
    while (!interrupted)
    {
      bridge.CheckStatus();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
  catch (const std::exception &error)
  {
    std::cerr << "Altimeter bridge failed: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
