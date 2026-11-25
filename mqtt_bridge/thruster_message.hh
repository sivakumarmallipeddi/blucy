#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace blucy
{
constexpr int kThrusterChannels = 6;

// Limits of the real firmware driver (mqtt_thrusters process_input_topics): it reads the
// payload with sscanf("%d ") and ignores references outside [-4500, 4499].
constexpr int kDriverMinVelocityReference = -4500;
constexpr int kDriverMaxVelocityReference = 4499;

// Saturation applied to the Gazebo command; matches rpm_min/rpm_max in blucy.urdf and the
// ThrustMapping output saturation of +/-3000.
constexpr double kMaxMotorRpm = 3000.0;

struct VelocityReference
{
  double value;
  std::uint64_t timestamp;
  double std;
};

struct ThrusterChannelMapping
{
  int gazeboThruster;  // N in /blucy/thrusterN/rpm
  double sign;         // +1 or -1
  double scale;        // Gazebo motor rpm per firmware velocity reference unit
};

// Firmware channel (1-based, index 0 = VelocityReference1) -> Gazebo thruster.
extern const std::array<ThrusterChannelMapping, kThrusterChannels> kThrusterChannelTable;

// Parses a firmware Variable payload "value timestamp valid std". Throws
// std::invalid_argument for malformed payloads, non-finite numbers or valid != 1.
VelocityReference ParseVelocityReference(const std::string &payload);

// Returns the channel (1..6) for "thrusters/VelocityReferenceN"; throws otherwise.
int VelocityReferenceChannel(const std::string &topic);

std::string VelocityReferenceTopic(int channel);
std::string GazeboRpmTopic(int gazeboThruster);

// Thruster power, as switched by the ground station through mqtt_ana_dig_io. topics.cfg
// pairs channel N with digital output DO0(N-1) (thruster-*-power-command) and reports
// it on digital input DI0(N-1) (thruster-*-power-status): HR DI00, HL DI01, VF DI02,
// VR DI03, BOW DI04, STERN DI05. The bridge follows the status, not the command, like
// a real motor that only runs once its power is actually on.
std::string PowerStatusTopic(int channel);
// Returns the channel (1..6) for a thruster power status topic; throws otherwise.
int PowerStatusChannel(const std::string &topic);
// Parses an mqtt_ana_dig_io status payload "value timestamp valid" and returns true
// for power on (value 1), false for off (value 0). Throws std::invalid_argument for
// any other value, a malformed payload or valid != 1.
bool ParsePowerStatus(const std::string &payload);

// Converts a firmware velocity reference to the Gazebo motor rpm command using the
// channel table, the extra scale factor and kMaxMotorRpm saturation. The value is
// truncated toward zero first, as the real driver's sscanf("%d") does. Throws
// std::invalid_argument for invalid channels, non-finite input or references the
// real driver would reject.
double VelocityReferenceToRpm(int channel, double value, double scale = 1.0);

// Smallest accepted --timeout. ThrustMapping publishes every NGC_SLEEP (100 ms) plus up
// to MAX_MQTT_LOOP_WAIT (100 ms) in its MQTT loop, so a shorter timeout would zero
// channels between consecutive valid commands.
constexpr double kMinWatchdogTimeoutSeconds = 0.3;
constexpr double kDefaultWatchdogTimeoutSeconds = 0.5;

struct ThrusterBridgeOptions
{
  std::string socket;
  double timeoutSeconds = kDefaultWatchdogTimeoutSeconds;
  double scale = 1.0;
  bool verbose = false;
  bool ignorePower = false;  // --ignore-power: run every thruster regardless of its power
  bool help = false;
};

// Parses the thruster_bridge arguments (without argv[0]). Returns std::nullopt for
// invalid usage. "--help" alone sets help; otherwise --socket is required, --timeout
// must be finite and >= kMinWatchdogTimeoutSeconds, --scale finite and positive.
std::optional<ThrusterBridgeOptions> ParseThrusterBridgeArgs(const std::vector<std::string> &args);
std::string ThrusterBridgeUsage(const std::string &program);

// Per-channel liveness and command state for the bridge, with injected time so it can
// be unit tested. A channel is alive while ANY message arrives on its topic within the
// timeout (a rejected payload keeps it alive and the last accepted rpm is held, like
// the real driver). A channel that is stale or has never had an accepted command is
// commanded 0 rpm on every Tick.
class ThrusterWatchdog
{
public:
  using Clock = std::chrono::steady_clock;

  explicit ThrusterWatchdog(std::chrono::duration<double> timeout);

  // Records an accepted command; returns true if it differs from the held one.
  bool Accept(int channel, double rpm, Clock::time_point now);
  // Records a rejected payload on a valid channel topic; returns true only for the first
  // rejection since the last accepted command or expiry (rate-limits the log).
  bool Reject(int channel, Clock::time_point now);

  struct TickResult
  {
    std::array<bool, kThrusterChannels> expired{};  // went stale on this tick
    std::array<bool, kThrusterChannels> zero{};     // command 0 rpm now
  };
  TickResult Tick(Clock::time_point now);

  // Forgets all state (MQTT disconnect); all channels are zeroed on the next Tick.
  void Reset();

  std::optional<double> HeldRpm(int channel) const;
  std::chrono::duration<double> Timeout() const { return timeout; }

private:
  struct Channel
  {
    std::optional<Clock::time_point> lastSeen;
    std::optional<double> rpm;
    bool rejectionLogged = false;
  };
  Channel &At(int channel);
  const Channel &At(int channel) const;

  std::chrono::duration<double> timeout;
  std::array<Channel, kThrusterChannels> channels;
};
}
