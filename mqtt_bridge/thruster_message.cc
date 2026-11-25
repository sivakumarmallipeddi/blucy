#include "thruster_message.hh"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <stdexcept>
#include <string_view>
#include <sstream>
#include <system_error>

namespace blucy
{
// ===========================================================================
// THRUSTER CHANNEL TABLE -- measured in Gazebo
// Firmware channel (topics.cfg): 1=HR, 2=HL, 3=VF, 4=VR, 5=BOW, 6=STERN.
//
// Firmware intent (ThrustMapping.cpp execute(), body forces in FRD: +fu forward,
// +fv starboard, +fw down, +tr clockwise):
//   hl = 30*fu, hr = -30*fu, vf = vr = -30*fw, bow = 30*(-fv-tr), stern = 30*(-fv+tr)
// so a POSITIVE command means: HR aft thrust, HL forward thrust, VF/VR upward thrust,
// BOW/STERN a port force.
//
// Measured with gazebo/test_thruster_directions.py (+/-2000 rpm, one fresh headless
// server per thruster, baseline-subtracted body-frame displacement after ~3 s): a
// POSITIVE /blucy/thrusterN/rpm gives
//   thruster1 (port, FLU y=+0.233)  aft thrust       dx=-0.24 m, yaw -9 deg
//   thruster2 (stbd, FLU y=-0.232)  forward thrust   dx=+0.25 m, yaw -9 deg
//   thruster3 (front vertical)      downward thrust  dz=+0.20 m, pitch -5.9 deg
//   thruster4 (rear vertical)       downward thrust  dz=+0.15 m, pitch +8.7 deg
//   thruster5 (bow tunnel)          starboard force  dy=+0.12 m, yaw +14 deg
//   thruster6 (stern tunnel)        starboard force  dy=+0.11 m, yaw -17 deg
// Every sign flipped cleanly at -2000 rpm; baseline drift was 0.0005 m / 0.06 deg.
// Hence every channel needs sign -1, and HR/HL go to the physical starboard/port
// thrusters (thruster2/thruster1). With this table +fu/+fv/+fw/+tr move the vehicle
// forward/starboard/down/clockwise. Assumes the firmware uses FRD for fu..tr (supported
// by VerPosControl/AngPosControl error signs; fv not cross-checked).
//
// Scale 1.0: the firmware value is the Faulhaber "V" velocity command in motor rpm,
// and /blucy/thrusterN/rpm is also motor rpm (the plugin divides by its 4:1 gear
// reduction itself).
// ===========================================================================
const std::array<ThrusterChannelMapping, kThrusterChannels> kThrusterChannelTable{{
    {2, -1.0, 1.0},  // VelocityReference1 HR    -> /blucy/thruster2/rpm (starboard)
    {1, -1.0, 1.0},  // VelocityReference2 HL    -> /blucy/thruster1/rpm (port)
    {3, -1.0, 1.0},  // VelocityReference3 VF    -> /blucy/thruster3/rpm
    {4, -1.0, 1.0},  // VelocityReference4 VR    -> /blucy/thruster4/rpm
    {5, -1.0, 1.0},  // VelocityReference5 BOW   -> /blucy/thruster5/rpm
    {6, -1.0, 1.0},  // VelocityReference6 STERN -> /blucy/thruster6/rpm
}};

namespace
{
constexpr char kVelocityReferencePrefix[] = "thrusters/VelocityReference";
constexpr char kPowerStatusPrefix[] = "ana_dig_io/DI0";
constexpr char kVelocityReferenceName[] = "Velocity reference";
constexpr char kPowerStatusName[] = "Thruster power status";

// Takes the next space-separated field off `rest`. `last` says whether it must be the
// final field. `what` names the payload in error messages.
std::string_view NextField(std::string_view &rest, bool last, const char *what)
{
  const auto end = rest.find(' ');
  if (last != (end == std::string_view::npos))
    throw std::invalid_argument(std::string(what) +
                                (last ? " has trailing data" : " has too few fields"));
  const auto field = rest.substr(0, end);
  if (field.empty())
    throw std::invalid_argument(std::string(what) + " has an empty field");
  rest = last ? std::string_view() : rest.substr(end + 1);
  return field;
}

template <typename T>
T ParseNumber(std::string_view field, const char *what, const char *name)
{
  T result{};
  const auto [end, error] = std::from_chars(field.data(), field.data() + field.size(), result);
  if (error != std::errc() || end != field.data() + field.size())
    throw std::invalid_argument(std::string("Invalid ") + what + ' ' + name);
  return result;
}
}

VelocityReference ParseVelocityReference(const std::string &payload)
{
  const char *what = kVelocityReferenceName;
  std::string_view rest(payload);
  const auto valueField = NextField(rest, false, what);
  const auto timestampField = NextField(rest, false, what);
  const auto validField = NextField(rest, false, what);
  const auto stdField = NextField(rest, true, what);

  VelocityReference reference{};
  reference.value = ParseNumber<double>(valueField, what, "value");
  reference.timestamp = ParseNumber<std::uint64_t>(timestampField, what, "timestamp");
  const int valid = ParseNumber<int>(validField, what, "valid flag");
  reference.std = ParseNumber<double>(stdField, what, "std");
  if (!std::isfinite(reference.value) || !std::isfinite(reference.std))
    throw std::invalid_argument("Velocity reference must be finite");
  if (valid != 1)
    throw std::invalid_argument("Velocity reference is not marked valid");
  return reference;
}

int VelocityReferenceChannel(const std::string &topic)
{
  const std::string_view view(topic);
  const std::string_view prefix(kVelocityReferencePrefix);
  if (view.size() != prefix.size() + 1 || view.substr(0, prefix.size()) != prefix)
    throw std::invalid_argument("Not a thruster velocity reference topic: " + topic);
  const char digit = view.back();
  if (digit < '1' || digit > '0' + kThrusterChannels)
    throw std::invalid_argument("Invalid thruster channel in topic: " + topic);
  return digit - '0';
}

std::string VelocityReferenceTopic(int channel)
{
  if (channel < 1 || channel > kThrusterChannels)
    throw std::invalid_argument("Invalid thruster channel");
  return kVelocityReferencePrefix + std::to_string(channel);
}

std::string PowerStatusTopic(int channel)
{
  if (channel < 1 || channel > kThrusterChannels)
    throw std::invalid_argument("Invalid thruster channel");
  return kPowerStatusPrefix + std::to_string(channel - 1);
}

int PowerStatusChannel(const std::string &topic)
{
  const std::string_view view(topic);
  const std::string_view prefix(kPowerStatusPrefix);
  if (view.size() != prefix.size() + 1 || view.substr(0, prefix.size()) != prefix)
    throw std::invalid_argument("Not a thruster power status topic: " + topic);
  const char digit = view.back();
  if (digit < '0' || digit > '0' + kThrusterChannels - 1)
    throw std::invalid_argument("Not a thruster power status topic: " + topic);
  return digit - '0' + 1;
}

bool ParsePowerStatus(const std::string &payload)
{
  const char *what = kPowerStatusName;
  std::string_view rest(payload);
  const auto valueField = NextField(rest, false, what);
  const auto timestampField = NextField(rest, false, what);
  const auto validField = NextField(rest, true, what);
  const int value = ParseNumber<int>(valueField, what, "value");
  ParseNumber<std::uint64_t>(timestampField, what, "timestamp");
  const int valid = ParseNumber<int>(validField, what, "valid flag");
  if (valid != 1)
    throw std::invalid_argument("Thruster power status is not marked valid");
  if (value != 0 && value != 1)
    throw std::invalid_argument("Thruster power status must be 0 or 1");
  return value == 1;
}

std::string GazeboRpmTopic(int gazeboThruster)
{
  if (gazeboThruster < 1 || gazeboThruster > kThrusterChannels)
    throw std::invalid_argument("Invalid Gazebo thruster index");
  return "/blucy/thruster" + std::to_string(gazeboThruster) + "/rpm";
}

double VelocityReferenceToRpm(int channel, double value, double scale)
{
  if (channel < 1 || channel > kThrusterChannels)
    throw std::invalid_argument("Invalid thruster channel");
  if (!std::isfinite(value))
    throw std::invalid_argument("Velocity reference must be finite");
  if (!std::isfinite(scale) || scale <= 0)
    throw std::invalid_argument("Velocity reference scale must be finite and positive");
  const double reference = std::trunc(value);
  if (reference < kDriverMinVelocityReference || reference > kDriverMaxVelocityReference)
    throw std::invalid_argument("Velocity reference outside the driver range");
  const auto &mapping = kThrusterChannelTable[static_cast<std::size_t>(channel - 1)];
  const double rpm = std::clamp(mapping.sign * mapping.scale * scale * reference,
                                -kMaxMotorRpm, kMaxMotorRpm);
  return rpm == 0 ? 0.0 : rpm;
}

namespace
{
bool ParseOptionNumber(const std::string &text, double minimum, bool inclusive, double &result)
{
  double value{};
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
  if (text.empty() || error != std::errc() || end != text.data() + text.size() ||
      !std::isfinite(value) || (inclusive ? value < minimum : value <= minimum))
    return false;
  result = value;
  return true;
}
}

std::optional<ThrusterBridgeOptions> ParseThrusterBridgeArgs(const std::vector<std::string> &args)
{
  ThrusterBridgeOptions options;
  if (args.size() == 1 && (args[0] == "--help" || args[0] == "-h"))
  {
    options.help = true;
    return options;
  }
  bool seenTimeout = false, seenScale = false;
  for (std::size_t i = 0; i < args.size(); ++i)
  {
    const auto &option = args[i];
    if (option == "--verbose" && !options.verbose)
    {
      options.verbose = true;
      continue;
    }
    if (option == "--ignore-power" && !options.ignorePower)
    {
      options.ignorePower = true;
      continue;
    }
    if (i + 1 >= args.size())
      return std::nullopt;
    const auto &value = args[++i];
    if (option == "--socket" && options.socket.empty() && !value.empty())
      options.socket = value;
    else if (option == "--timeout" && !seenTimeout &&
             ParseOptionNumber(value, kMinWatchdogTimeoutSeconds, true, options.timeoutSeconds))
      seenTimeout = true;
    else if (option == "--scale" && !seenScale && ParseOptionNumber(value, 0.0, false, options.scale))
      seenScale = true;
    else
      return std::nullopt;
  }
  if (options.socket.empty())
    return std::nullopt;
  return options;
}

std::string ThrusterBridgeUsage(const std::string &program)
{
  std::ostringstream usage;
  usage << "Usage: " << program << " --socket <local-test-broker-socket>"
        << " [--timeout <seconds, >= " << kMinWatchdogTimeoutSeconds << ", default "
        << kDefaultWatchdogTimeoutSeconds << ">]"
        << " [--scale <rpm per velocity reference unit, default 1>] [--verbose]"
        << " [--ignore-power]\n"
        << "Bridges firmware thrusters/VelocityReference1..6 (motor rpm) to "
        << "/blucy/thrusterN/rpm. --verbose prints each changed command on stdout.\n"
        << "A thruster runs only while its power status (ana_dig_io/DI00..DI05) is 1;\n"
        << "every thruster starts unpowered. --ignore-power runs them regardless.\n";
  return usage.str();
}

ThrusterWatchdog::ThrusterWatchdog(std::chrono::duration<double> timeout) : timeout(timeout)
{
  if (!(timeout.count() > 0) || !std::isfinite(timeout.count()))
    throw std::invalid_argument("Watchdog timeout must be finite and positive");
}

ThrusterWatchdog::Channel &ThrusterWatchdog::At(int channel)
{
  if (channel < 1 || channel > kThrusterChannels)
    throw std::invalid_argument("Invalid thruster channel");
  return channels[static_cast<std::size_t>(channel - 1)];
}

const ThrusterWatchdog::Channel &ThrusterWatchdog::At(int channel) const
{
  return const_cast<ThrusterWatchdog *>(this)->At(channel);
}

bool ThrusterWatchdog::Accept(int channel, double rpm, Clock::time_point now)
{
  auto &state = At(channel);
  const bool changed = !state.rpm || *state.rpm != rpm;
  state.lastSeen = now;
  state.rpm = rpm;
  state.rejectionLogged = false;
  return changed;
}

bool ThrusterWatchdog::Reject(int channel, Clock::time_point now)
{
  auto &state = At(channel);
  state.lastSeen = now;
  const bool log = !state.rejectionLogged;
  state.rejectionLogged = true;
  return log;
}

ThrusterWatchdog::TickResult ThrusterWatchdog::Tick(Clock::time_point now)
{
  TickResult result;
  for (std::size_t i = 0; i < channels.size(); ++i)
  {
    auto &state = channels[i];
    if (state.lastSeen && now - *state.lastSeen > timeout)
    {
      state = Channel{};
      result.expired[i] = true;
    }
    result.zero[i] = !state.rpm;
  }
  return result;
}

void ThrusterWatchdog::Reset()
{
  channels = {};
}

std::optional<double> ThrusterWatchdog::HeldRpm(int channel) const
{
  return At(channel).rpm;
}
}
