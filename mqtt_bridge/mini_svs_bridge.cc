#include "mini_svs_message.hh"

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
constexpr char kGazeboTopic[] = "/blucy/sensors/depth";
constexpr std::array<const char *, 2> kTopics{"miniSVS/pressure", "miniSVS/soundSpeed"};
constexpr std::array<const char *, 2> kMiniCtTopics{"miniCT/temperature", "miniCT/conductivity"};
volatile std::sig_atomic_t interrupted = 0;
void HandleSignal(int) { interrupted = 1; }

class MiniSvsBridge
{
public:
  explicit MiniSvsBridge(const std::string &socket, bool withMiniCt)
      : withMiniCt(withMiniCt)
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

  ~MiniSvsBridge()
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

  void OnDepth(const ignition::msgs::Double &depth)
  {
    std::array<std::string, 2> payloads;
    std::array<std::string, 2> miniCtPayloads;
    try
    {
      payloads = blucy::DepthToMiniSvsPayloads(depth);
      if (withMiniCt)
        miniCtPayloads = blucy::MiniCtPayloads(depth.header());
    }
    catch (const std::invalid_argument &problem)
    {
      Fail(std::string("Invalid depth message: ") + problem.what());
      return;
    }
    if (!Publish(kTopics, payloads) || (withMiniCt && !Publish(kMiniCtTopics, miniCtPayloads)))
      return;
    std::lock_guard<std::mutex> lock(mutex);
    lastMessage = std::chrono::steady_clock::now();
  }

  void CheckStatus()
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!error.empty())
      throw std::runtime_error(error);
    if (std::chrono::steady_clock::now() - lastMessage > std::chrono::seconds(30))
      throw std::runtime_error("No depth message received for 30 seconds");
  }

private:
  bool Publish(const std::array<const char *, 2> &topics,
               const std::array<std::string, 2> &payloads)
  {
    for (std::size_t i = 0; i < topics.size(); ++i)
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

  static void OnConnect(struct mosquitto *, void *data, int result)
  {
    auto &bridge = *static_cast<MiniSvsBridge *>(data);
    std::lock_guard<std::mutex> lock(bridge.mutex);
    if (result == 0)
      bridge.connected = true;
    else
      bridge.error = "MQTT broker rejected connection: " + std::to_string(result);
    bridge.condition.notify_all();
  }

  static void OnDisconnect(struct mosquitto *, void *data, int result)
  {
    auto &bridge = *static_cast<MiniSvsBridge *>(data);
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
  const bool withMiniCt;
};
}

int main(int argc, char **argv)
{
  if ((argc != 3 && argc != 4) || std::string(argv[1]) != "--socket" ||
      (argc == 4 && std::string(argv[3]) != "--with-mini-ct"))
  {
    std::cerr << "Usage: " << argv[0] << " --socket <local-test-broker-socket> [--with-mini-ct]\n";
    return 2;
  }
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);
  try
  {
    MiniSvsBridge bridge(argv[2], argc == 4);
    bridge.WaitForConnection();
    ignition::transport::Node node;
    if (!node.Subscribe(kGazeboTopic, &MiniSvsBridge::OnDepth, &bridge))
      throw std::runtime_error("Failed to subscribe to Gazebo depth topic");
    while (!interrupted)
    {
      bridge.CheckStatus();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
  catch (const std::exception &error)
  {
    std::cerr << "miniSVS bridge failed: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
