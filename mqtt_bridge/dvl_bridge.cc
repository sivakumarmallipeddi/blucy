#include "dvl_message.hh"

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
constexpr char kGazeboTopic[] = "/blucy/sensors/dvl";
constexpr std::array<const char *, 2> kTopics{"sensors/DVL/surge", "sensors/DVL/sway"};
volatile std::sig_atomic_t interrupted = 0;
void HandleSignal(int) { interrupted = 1; }

class DvlBridge
{
public:
  explicit DvlBridge(const std::string &socket)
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

  ~DvlBridge()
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
  }

  void OnDvl(const ignition::msgs::Param &dvl)
  {
    std::array<std::string, 2> payloads;
    try { payloads = blucy::DvlToPayloads(dvl); }
    catch (const std::invalid_argument &problem)
    {
      Fail(std::string("Invalid DVL message: ") + problem.what());
      return;
    }
    for (std::size_t i = 0; i < payloads.size(); ++i)
    {
      const int result = mosquitto_publish(client.get(), nullptr, kTopics[i],
          static_cast<int>(payloads[i].size()), payloads[i].data(), 1, false);
      if (result != MOSQ_ERR_SUCCESS)
      {
        Fail(std::string("MQTT publish failed: ") + mosquitto_strerror(result));
        return;
      }
      std::cout << kTopics[i] << ' ' << payloads[i] << std::endl;
    }
    std::lock_guard<std::mutex> lock(mutex);
    lastMessage = std::chrono::steady_clock::now();
  }

  void CheckStatus()
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!error.empty())
      throw std::runtime_error(error);
    if (std::chrono::steady_clock::now() - lastMessage > std::chrono::seconds(30))
      throw std::runtime_error("No DVL message received for 30 seconds");
  }

private:
  static void OnConnect(struct mosquitto *, void *data, int result)
  {
    auto &bridge = *static_cast<DvlBridge *>(data);
    std::lock_guard<std::mutex> lock(bridge.mutex);
    if (result == 0)
      bridge.connected = true;
    else
      bridge.error = "MQTT broker rejected connection: " + std::to_string(result);
    bridge.condition.notify_all();
  }

  static void OnDisconnect(struct mosquitto *, void *data, int result)
  {
    auto &bridge = *static_cast<DvlBridge *>(data);
    std::lock_guard<std::mutex> lock(bridge.mutex);
    bridge.connected = false;
    if (!bridge.stopping)
      bridge.error = std::string("MQTT broker disconnected: ") + mosquitto_strerror(result);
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
  std::chrono::steady_clock::time_point lastMessage;
  std::string error;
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
    DvlBridge bridge(argv[2]);
    bridge.WaitForConnection();
    ignition::transport::Node node;
    if (!node.Subscribe(kGazeboTopic, &DvlBridge::OnDvl, &bridge))
      throw std::runtime_error("Failed to subscribe to Gazebo DVL topic");
    while (!interrupted)
    {
      bridge.CheckStatus();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
  catch (const std::exception &error)
  {
    std::cerr << "DVL bridge failed: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
