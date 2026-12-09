#include "pinchy_hardware/feetech_system.hpp"
#include "SMS_STS.h"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <set>
#include <stdexcept>
#include <thread>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pinchy_hardware
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
static constexpr double radians_per_tick = 6.283185307179586 / 4096.0;
static const auto logger = rclcpp::get_logger("pinchy_hardware");
static void require(bool condition, const std::string & message)
{ if (!condition) throw std::runtime_error(message); }
static int integer(const std::string & text)
{
  size_t consumed = 0; int value = std::stoi(text, &consumed);
  require(consumed == text.size(), "Expected an integer, got: " + text); return value;
}
static double real(const std::string & text)
{
  size_t consumed = 0; double value = std::stod(text, &consumed);
  require(consumed == text.size(), "Expected a number, got: " + text); return value;
}

double Calibration::to_radians(int ticks, int feedback_tolerance) const
{
  require(feedback_tolerance >= 0 && feedback_tolerance <= 10 && ticks >= (unwrapped ? -32767 : 0) && ticks <= (unwrapped ? 32767 : 4095) &&
          ticks >= minimum - feedback_tolerance && ticks <= maximum + feedback_tolerance,
          "Measured ticks outside calibrated bounds");
  return direction * (ticks - zero) * radians_per_tick;
}
int Calibration::to_ticks(double radians) const
{
  require(std::isfinite(radians) && radians >= lower && radians <= upper,
          "Command outside calibrated joint bounds");
  auto ticks = std::lround(zero + direction * radians / radians_per_tick);
  if (unwrapped) {
    // +/-200 degrees is not an integer encoder tick. Round boundary goals
    // inward so a valid command cannot leave feedback outside strict relock
    // limits merely because it rounded 0.04 degrees past the endpoint.
    const double represented=direction*(ticks-zero)*radians_per_tick;
    if (represented>upper) ticks-=direction;
    if (represented<lower) ticks+=direction;
  }
  require(ticks >= minimum && ticks <= maximum, "Command crosses calibrated encoder bounds");
  return static_cast<int>(ticks);
}
void Calibration::validate() const
{
  require(id >= 1 && id <= 253 && (direction == 1 || direction == -1), "Invalid servo ID/direction");
  require(minimum >= (unwrapped ? -32767 : 0) && maximum <= (unwrapped ? 32767 : 4095) && minimum < maximum && zero >= minimum && zero <= maximum,
          "Invalid calibrated encoder range/zero");
  require(std::isfinite(lower) && std::isfinite(upper) && lower < upper &&
          std::isfinite(max_velocity) && max_velocity > 0 && max_velocity <= 1.6081463727875753,
          "Invalid calibrated radian limits/velocity (maximum 92.14 deg/s)");
  require(startup_tolerance_ticks >= 1 && startup_tolerance_ticks <= 19, "Invalid startup settling tolerance");
  to_ticks(lower); to_ticks(upper);
}
static int signed_position(int word) { return (word & 32768) ? -(word & 32767) : word; }
static int modulo_turn(int ticks) { return ((ticks % 4096)+4096)%4096; }
void EncoderTurns::anchor(int zero) { previous=modulo_turn(zero);total=zero;anchored=true; }
int EncoderTurns::observe(int native)
{
  require(anchored, "Unwrapped encoder requires confirmed startup zero");
  int raw=modulo_turn(native),delta=raw-previous;
  if (delta>2048) delta-=4096;
  if (delta<-2048) delta+=4096;
  if (std::abs(delta)>=2048) { anchored=false;throw std::runtime_error("Ambiguous half-turn encoder jump; restart at definite zero"); }
  const int candidate=total+delta;
  // Native absolute position independently witnesses the host wrap branch.
  // Reject power loss/counter reset or a missed complete turn, never guess it.
  if (candidate!=native) { anchored=false;throw std::runtime_error("Encoder turn counter reset/lost continuity; restart at definite zero"); }
  total=candidate;previous=raw;return total;
}

// A servo that did not answer (timeout/checksum) but reported no alarm status.
// The control loop tolerates a few of these in a row; anything else faults at once.
struct CommunicationMiss : std::runtime_error { using std::runtime_error::runtime_error; };

// Reuse the official protocol layer; replace only its Linux serial transport.
class CheckedPort : public SMS_STS
{
public:
  CheckedPort(const std::string & device, int timeout) : timeout_(timeout)
  {
    descriptor_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    require(descriptor_ >= 0, "Cannot open servo port: " + device);
    try {
      require(::flock(descriptor_, LOCK_EX | LOCK_NB) == 0, "Servo port is owned by another process");
      termios options{};
      require(tcgetattr(descriptor_, &options) == 0, "Cannot read serial attributes");
      cfmakeraw(&options);
      options.c_cflag &= ~(CSTOPB | CRTSCTS | PARENB | CSIZE);
      options.c_cflag |= CS8 | CLOCAL | CREAD;
      cfsetispeed(&options, B1000000); cfsetospeed(&options, B1000000);
      require(tcsetattr(descriptor_, TCSANOW, &options) == 0, "Cannot configure 1 Mbaud port");
    } catch (...) { ::close(descriptor_); descriptor_ = -1; throw; }
  }
  ~CheckedPort() { if (descriptor_ >= 0) ::close(descriptor_); }
  int byte(int id, int address)
  { auto value = readByte(id, address); checked(value >= 0, id); return value; }
  int word(int id, int address)
  { auto value = readWord(id, address); checked(value >= 0, id); return value; }
  void set_byte(int id, int address, int value)
  { checked(writeByte(id, address, value) == 1, id); }
  void set_word(int id, int address, int value)
  { checked(writeWord(id, address, value) == 1, id); }
  void checked(bool okay, int id)
  {
    if (okay && getLastError() == 0 && getState() == 0) return;
    const std::string message = "ID " + std::to_string(id) + ": SDK communication/status fault (communication=" +
            std::to_string(getLastError()) + ", status=" + std::to_string(getState()) + ")";
    if (getState() == 0) throw CommunicationMiss(message);
    throw std::runtime_error(message);
  }
protected:
  int writeSCS(unsigned char * bytes, int size) override
  { pending_.insert(pending_.end(), bytes, bytes + size); return size; }
  int writeSCS(unsigned char byte) override { pending_.push_back(byte); return 1; }
  void rFlushSCS() override
  {
    pending_.clear();
    deadline_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_);
    require(tcflush(descriptor_, TCIFLUSH) == 0, "Serial input flush failed");
  }
  bool ready(short events)
  {
    for (;;) {
      auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline_ - std::chrono::steady_clock::now()).count();
      if (remaining <= 0) return false;
      pollfd pfd{descriptor_, events, 0};
      int result = ::poll(&pfd, 1, static_cast<int>(remaining));
      if (result < 0 && errno == EINTR) continue;
      require(result >= 0 && !(pfd.revents & (POLLERR | POLLHUP | POLLNVAL)), "Serial port disconnected");
      return result > 0 && (pfd.revents & events);
    }
  }
  void wFlushSCS() override
  {
    size_t sent = 0;
    while (sent < pending_.size()) {
      require(ready(POLLOUT), "Serial write timeout");
      auto size = ::write(descriptor_, pending_.data() + sent, pending_.size() - sent);
      if (size < 0 && (errno == EINTR || errno == EAGAIN)) continue;
      require(size > 0, "Serial write failed"); sent += size;
    }
    pending_.clear();
  }
  int readSCS(unsigned char * bytes, int size) override
  {
    int received = 0;
    while (received < size && ready(POLLIN)) {
      auto count = ::read(descriptor_, bytes + received, size - received);
      if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
      require(count > 0, "Serial read failed"); received += count;
    }
    return received;
  }
  int readSCS(unsigned char * bytes, int size, unsigned long) override
  { return readSCS(bytes, size); }
private:
  int descriptor_ = -1, timeout_;
  std::vector<unsigned char> pending_;
  std::chrono::steady_clock::time_point deadline_;
};

FeetechSystem::FeetechSystem() = default;
FeetechSystem::~FeetechSystem() { release(); }

CallbackReturn FeetechSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  try {
    const auto & p = info_.hardware_parameters;
    require(p.at("calibration_confirmed") == "true" && p.at("motion_enabled") == "true",
            "Hardware requires reviewed calibration and explicit motion_enabled=true");
    device_ = p.at("port"); require(!device_.empty(), "Missing serial device");
    const auto adoption = p.find("adopt_zero_hold");
    adopt_zero_hold_ = adoption != p.end() && adoption->second == "true";
    timeout_ms_ = integer(p.at("timeout_ms"));
    speed_ = integer(p.at("speed")); acceleration_ = integer(p.at("acceleration"));
    torque_limit_ = integer(p.at("torque_limit"));
    max_feedback_age_ = real(p.at("max_feedback_age"));
    require(timeout_ms_ >= 1 && timeout_ms_ <= 100 && speed_ >= 1 && speed_ <= 1000 &&
            acceleration_ >= 1 && acceleration_ <= 80 && torque_limit_ >= 1 && torque_limit_ <= 1000 &&
            std::isfinite(max_feedback_age_) && max_feedback_age_ >= 0.05 && max_feedback_age_ <= 1,
            "Invalid timing/speed/acceleration/torque settings");
    require(!info_.joints.empty() && info_.joints.size() <= 6, "Expected 1 to 6 joints");
    std::set<int> ids;
    for (const auto & joint : info_.joints) {
      require(joint.command_interfaces.size() == 1 && joint.command_interfaces[0].name == "position" &&
              joint.state_interfaces.size() == 1 && joint.state_interfaces[0].name == "position",
              "Only measured position state and position command interfaces are supported");
      const auto & j = joint.parameters;
      Calibration c{integer(j.at("servo_id")), integer(j.at("zero_tick")),
        integer(j.at("direction")), integer(j.at("min_tick")), integer(j.at("max_tick")),
        real(j.at("min_radians")), real(j.at("max_radians")), real(j.at("max_velocity"))};
      auto tolerance = j.find("startup_tolerance_ticks");
      if (tolerance != j.end()) c.startup_tolerance_ticks = integer(tolerance->second);
      c.unwrapped = j.count("unwrapped") && (j.at("unwrapped")=="True" || j.at("unwrapped")=="true");
      if (c.unwrapped) {
        require(joint.name=="wrist_roll" && adopt_zero_hold_ && j.count("unwrap_zero_confirmed") &&
          (j.at("unwrap_zero_confirmed")=="True" || j.at("unwrap_zero_confirmed")=="true"),
          "Unwrapped wrist requires a confirmed guided-zero handoff");
        require(c.lower >= -200.0*M_PI/180.0-1e-12 && c.upper <= 200.0*M_PI/180.0+1e-12,
          "Unwrapped wrist exceeds owner-selected +/-200 degree envelope");
      }
      c.validate(); require(ids.insert(c.id).second, "Duplicate servo ID");
      calibration_.push_back(c);
    }
    size_t n = calibration_.size();
    turns_.resize(n);
    for (size_t i=0;i<n;++i) if (calibration_[i].unwrapped) turns_[i].anchor(calibration_[i].zero);
    positions_.resize(n); commands_.resize(n); previous_commands_.resize(n);
    ticks_.resize(n); goal_ticks_.resize(n); voltages_.resize(n); temperatures_.resize(n);
    hot_counts_.assign(n, 0);
    if (rclcpp::ok()) {
      auto options = rclcpp::NodeOptions().use_global_arguments(false).start_parameter_services(false);
      safety_node_ = std::make_shared<rclcpp::Node>("pinchy_hardware_safety", options);
      auto qos = rclcpp::QoS(1).transient_local().reliable();
      safety_status_ = safety_node_->create_publisher<std_msgs::msg::String>("/arm_safety/status", qos);
      held_publisher_ = safety_node_->create_publisher<sensor_msgs::msg::JointState>("/arm_safety/held_positions", qos);
      held_realtime_ = std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(held_publisher_);
      held_realtime_->lock();
      held_realtime_->msg_.position.resize(n);
      for (const auto & joint : info_.joints) held_realtime_->msg_.name.push_back(joint.name);
      held_realtime_->unlock();
      goal_publisher_ = safety_node_->create_publisher<sensor_msgs::msg::JointState>(
        "/arm_diagnostics/servo_goal_positions", rclcpp::SensorDataQoS().keep_last(1));
      goal_realtime_ = std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(goal_publisher_);
      goal_realtime_->lock();
      goal_realtime_->msg_.position.resize(n);
      for (const auto & joint : info_.joints) goal_realtime_->msg_.name.push_back(joint.name);
      goal_realtime_->unlock();
      reset_service_ = safety_node_->create_service<std_srvs::srv::Trigger>("/arm_safety/reset",
        [this](std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          response->success = false;
          response->message = "Recovery requires a safety hold, four healthy feedback cycles, and a replacement hold at the last accepted command";
          if (!active_ || free_drive_ || !faulted_ || healthy_cycles_ < 4 || held_commands_.size() != commands_.size() ||
              std::chrono::duration<double>(std::chrono::steady_clock::now()-last_feedback_).count() > max_feedback_age_) return;
          for (size_t i=0; i<commands_.size(); ++i) {
            if (!std::isfinite(commands_[i]) || std::abs(commands_[i]-held_commands_[i]) > 1e-7 ||
                temperatures_[i] >= 60 || hot_counts_[i] != 0) return;
          }
          previous_commands_ = commands_;
          last_write_ = std::chrono::steady_clock::now();
          faulted_ = false;
          response->success = true; response->message = "Recovered to powered hold; old trajectory discarded";
          announce("READY");
        });
      safety_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
      safety_executor_->add_node(safety_node_);

      pause_publisher_ = safety_node_->create_publisher<control_msgs::msg::SpeedScalingFactor>(
        "/arm_controller/speed_scaling_input", qos);
      controller_subscription_ = safety_node_->create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
        "/arm_controller/controller_state", 10, [this](const control_msgs::msg::JointTrajectoryControllerState & message) {
          controller_paused_ = message.speed_scaling_factor == 0.0;
          last_controller_ = std::chrono::steady_clock::now();
        });
      free_drive_service_ = safety_node_->create_service<std_srvs::srv::SetBool>("/arm_safety/free_drive",
        [this](std::shared_ptr<std_srvs::srv::SetBool::Request> request,
               std::shared_ptr<std_srvs::srv::SetBool::Response> response) { set_free_drive(request->data, *response); });
    }
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "Configuration rejected: %s", e.what()); return CallbackReturn::ERROR;
  }
}
std::vector<hardware_interface::StateInterface> FeetechSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> result;
  for (size_t i = 0; i < positions_.size(); ++i)
    result.emplace_back(info_.joints[i].name, "position", &positions_[i]);
  return result;
}
std::vector<hardware_interface::CommandInterface> FeetechSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> result;
  for (size_t i = 0; i < commands_.size(); ++i)
    result.emplace_back(info_.joints[i].name, "position", &commands_[i]);
  return result;
}
class TorqueStateError : public std::runtime_error { public: using std::runtime_error::runtime_error; };
void FeetechSystem::wait_torque(bool enabled, const std::string & stage)
{
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(150);
  while (true) {
    try { sample(enabled);return; }
    catch (const TorqueStateError & error) {
      if (std::chrono::steady_clock::now()>=deadline) throw std::runtime_error(stage+": "+error.what());
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }
}
std::string FeetechSystem::free_drive_off() noexcept
{
  std::string errors;
  for (const auto & c : calibration_) {
    try {
      if (port_->byte(c.id,40)!=0) port_->set_byte(c.id,40,0);
      require(port_->byte(c.id,40)==0,"torque-off readback mismatch");
    } catch (const std::exception &) {
      try { port_->set_byte(c.id,40,0);require(port_->byte(c.id,40)==0,"torque-off readback mismatch"); }
      catch (const std::exception & e) { errors+="ID "+std::to_string(c.id)+": "+e.what()+"; "; }
    }
  }
  return errors;
}
void FeetechSystem::sample(bool require_torque)
{
  const auto sample_started = std::chrono::steady_clock::now();
  const auto goal_stamp = safety_node_ ? safety_node_->get_clock()->now() : rclcpp::Time(0);
  std::vector<double> measured(positions_.size());
  for (size_t i = 0; i < calibration_.size(); ++i) {
    auto id = calibration_[i].id;
    // One snapshot includes torque, actual goal and health/position feedback.
    // Six transactions per sweep instead of twelve reduces USB turnaround gaps.
    unsigned char data[26]{}; // Registers 40..65
    port_->checked(port_->Read(id, 40, data, 26) == 26, id);
    require(data[25] == 0, "ID " + std::to_string(id) + ": servo alarm register nonzero");
    ticks_[i] = data[16] | (data[17] << 8);
    goal_ticks_[i] = data[2] | (data[3] << 8);
    if (calibration_[i].unwrapped) {
      ticks_[i]=turns_[i].observe(signed_position(ticks_[i]));
      goal_ticks_[i]=signed_position(goal_ticks_[i]);
    }
    // Commands remain strictly bounded; measurements may differ by up to ten
    // encoder ticks because of servo deadband/quantization at a boundary goal.
    measured[i] = calibration_[i].to_radians(ticks_[i], 10);
    require(measured[i] >= calibration_[i].lower - 10*radians_per_tick - 1e-12 &&
            measured[i] <= calibration_[i].upper + 10*radians_per_tick + 1e-12,
            "Measured joint angle outside calibrated bounds");
    voltages_[i] = data[22] / 10.0; temperatures_[i] = data[23];
    require(voltages_[i] >= 10 && voltages_[i] <= 13, "Servo supply outside 10..13 V");
    if (temperatures_[i] >= 60) {
      const int first = data[23], direct = port_->byte(id, 63), block = port_->word(id, 62);
      const int repeated = block >> 8, status = port_->byte(id, 65);
      const bool cool = direct < 60 && repeated < 60 && std::abs(direct-repeated) <= 2 && status == 0;
      hot_counts_[i] = cool ? 0 : std::min(4, hot_counts_[i]+1);
      if (!faulted_) RCLCPP_WARN(logger, "ID %d temperature check %d/4: initial=%d C, direct=%d C, block=%d C, status=0x%02x; %s",
                  id, hot_counts_[i], first, direct, repeated, status,
                  cool ? "isolated high sample, rechecks cool" : "suspect reading");
      require(status == 0, "ID " + std::to_string(id) + ": servo alarm during thermal recheck");
      require(faulted_ || hot_counts_[i] < 4, "ID " + std::to_string(id) + ": four consecutive suspect temperature checks; initial=" +
              std::to_string(first) + ", direct=" + std::to_string(direct) + ", block=" +
              std::to_string(repeated) + ", status=" + std::to_string(status));
      require((block & 255) >= 100 && (block & 255) <= 130, "Voltage recheck outside 10..13 V");
      temperatures_[i] = direct;
    } else hot_counts_[i] = 0;
    if (data[0]!=(require_torque?1:0)) throw TorqueStateError("ID "+std::to_string(id)+
      ": unexpected servo torque state; expected="+std::to_string(require_torque?1:0)+", observed="+std::to_string(data[0]));
  }
  require(std::chrono::duration<double>(std::chrono::steady_clock::now() - sample_started).count()
          <= max_feedback_age_, "Feedback sweep exceeded maximum age");
  std::copy(measured.begin(), measured.end(), positions_.begin());
  // Timestamp the oldest observation, not the end of the sequential sweep.
  last_feedback_ = sample_started;
  publish_servo_goals(goal_stamp);
}
CallbackReturn FeetechSystem::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    port_ = std::make_unique<CheckedPort>(device_, timeout_ms_);
    for (const auto & c : calibration_) {
      require(port_->word(c.id, 3) == 777, "Expected STS3215 model 777");
      require(port_->byte(c.id, 5) == c.id && port_->byte(c.id, 33) == 0 && port_->byte(c.id, 30) == 1,
              "Require matching ID, position mode 0, resolution 1; configure with bench tools first");
      if (c.unwrapped) require(port_->word(c.id,9)==0 && port_->word(c.id,11)==0 && (port_->byte(c.id,18)&16),
        "Wrist needs verified multi-turn absolute position configuration; run tools/configure_wrist_roll.py first");
    }
    sample(adopt_zero_hold_);
    if (adopt_zero_hold_) {
      verify_zero_hold();
      std::fill(commands_.begin(), commands_.end(), 0.0);
    } else {
      for (size_t i = 0; i < positions_.size(); ++i) calibration_[i].to_ticks(positions_[i]);
      commands_ = positions_;
    }
    previous_commands_ = commands_;
    faulted_ = false; return CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    // No enable/write has occurred in configure. Leave existing external state alone.
    RCLCPP_ERROR(logger, "Configure failed: %s", e.what()); port_.reset(); return CallbackReturn::ERROR;
  }
}
void FeetechSystem::verify_zero_hold()
{
  for (size_t i = 0; i < calibration_.size(); ++i) {
    const auto & c = calibration_[i];
    c.to_ticks(0.0);
    require(std::abs(ticks_[i] - c.zero) <= c.startup_tolerance_ticks && (c.unwrapped ? signed_position(port_->word(c.id,42)) : port_->word(c.id,42)) == c.zero,
            "Zero-hold handoff requires each measured position near zero and goal at its calibrated zero");
    require(port_->word(c.id, 48) == torque_limit_, "Zero-hold handoff torque limit mismatch");
  }
}
CallbackReturn FeetechSystem::on_activate(const rclcpp_lifecycle::State &)
{
  try {
    require(port_ && !faulted_, "Cleanup and reconfigure hardware after a fault");
    if (adopt_zero_hold_) {
      sample(true); verify_zero_hold();
      std::fill(commands_.begin(), commands_.end(), 0.0);
      previous_commands_ = commands_; last_write_ = std::chrono::steady_clock::now(); active_ = true;
      announce("READY");
      RCLCPP_INFO(logger, "Adopted six calibrated zero holds without disabling torque");
      return CallbackReturn::SUCCESS;
    }
    sample(false); commands_ = positions_; previous_commands_ = positions_;
    for (size_t i = 0; i < positions_.size(); ++i) calibration_[i].to_ticks(positions_[i]);
    for (size_t i = 0; i < calibration_.size(); ++i) {
      auto id = calibration_[i].id;
      port_->set_word(id, 48, torque_limit_);
      require(port_->word(id, 48) == torque_limit_, "Torque RAM limit readback mismatch");
      port_->checked(port_->WritePosEx(id, ticks_[i], speed_, acceleration_) == 1, id);
      require(port_->word(id, 42) == ticks_[i], "Startup hold goal readback mismatch");
    }
    for (const auto & c : calibration_) port_->set_byte(c.id, 40, 1);
    sample(true);
    for (size_t i = 0; i < positions_.size(); ++i)
      require(std::abs(positions_[i] - commands_[i]) <= 5 * radians_per_tick,
              "Startup hold moved by more than 5 ticks");
    last_write_ = std::chrono::steady_clock::now(); active_ = true;
    announce("READY");
    RCLCPP_INFO(logger, "Hardware active at measured pose; no automatic home movement");
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & e) { fault(e); return CallbackReturn::ERROR; }
}
void FeetechSystem::set_free_drive(bool enable, std_srvs::srv::SetBool::Response & response)
{
  response.success = false;
  try {
    const auto now = std::chrono::steady_clock::now();
    require(active_ && port_, "Hardware is not active");
    require(controller_paused_ && std::chrono::duration<double>(now-last_controller_).count() <= .5,
            "Free drive requires a fresh paused-controller acknowledgement");
    require(std::chrono::duration<double>(now-last_feedback_).count() <= max_feedback_age_ &&
            healthy_cycles_ >= 4 && stationary_cycles_ >= 4,
            "Support and hold the arm still; four healthy stationary samples are required");
    if (enable) {
      require(!faulted_, "Recover existing faults before starting free drive");
      require(!free_drive_, "Free drive is already active");
      // This is an explicitly requested mode, separate from powered Stop/fault.
      // Set the mode before writes so a failed transition never resumes goals.
      free_drive_ = true;
      std::string error;
      for (const auto & c : calibration_) {
        try { port_->set_byte(c.id, 40, 0); }
        catch (const std::exception & e) { error += std::string(e.what())+"; "; }
      }
      require(error.empty(), "Torque release incomplete: "+error);
      wait_torque(false,"Free-drive release verification");
      healthy_cycles_ = stationary_cycles_ = 0;
      publish_targets(positions_);
      announce("FREE_DRIVE: torque off; support the arm; End free drive locks at measured pose");
      response.success = true; response.message = "Free drive started; six torques verified off. Support the arm.";
    } else {
      require(free_drive_, "Free drive is not active");
      const auto captured = positions_;
      for (size_t i=0; i<commands_.size(); ++i) {
        calibration_[i].to_ticks(captured[i]);
        require(std::isfinite(commands_[i]) && std::abs(commands_[i]-captured[i]) <= 2*radians_per_tick,
                "Replace the paused controller trajectory with a hold at current feedback before relocking");
      }
      // End explicitly authorizes a measured-pose relock. Stage and verify each
      // axis's new goal BEFORE enabling that axis. Do not assume a position
      // write leaves that servo torque-off; some firmware can activate on goal.
      // Other axes stay off until their own current-pose target is installed.
      for (size_t i=0; i<calibration_.size(); ++i) {
        const auto & c = calibration_[i];
        require(port_->byte(c.id, 40) == 0, "ID "+std::to_string(c.id)+": unexpected torque before current-pose staging");
        const int raw=port_->word(c.id,56), current=c.unwrapped?signed_position(raw):raw;
        require(std::abs(calibration_[i].to_radians(current,10)-captured[i])<=2*radians_per_tick,
          "ID "+std::to_string(c.id)+": arm moved before relock; hold still and retry");
        port_->checked(port_->WritePosEx(c.id, c.to_ticks(captured[i]), speed_, acceleration_) == 1, c.id);
        require((c.unwrapped ? signed_position(port_->word(c.id,42)) : port_->word(c.id,42)) == c.to_ticks(captured[i]), "Relock preload readback mismatch");
        port_->set_byte(c.id,40,1);
      }
      wait_torque(true,"Relock enable verification");
      for (size_t i=0; i<positions_.size(); ++i) {
        require(temperatures_[i]<60 && hot_counts_[i]==0,"Servo health changed during relock; remain supported and retry after correcting it");
        require(std::abs(positions_[i]-captured[i]) <= 5*radians_per_tick, "Arm moved during torque enable");
      }
      commands_ = previous_commands_ = held_commands_ = captured;
      last_write_ = std::chrono::steady_clock::now();
      free_drive_ = false; faulted_ = false;
      publish_targets(captured); announce("READY");
      response.success = true; response.message = "Free drive ended; holding the captured measured pose. Old trajectory discarded.";
    }
  } catch (const std::exception & e) {
    response.message = e.what();
    if (free_drive_) {
      const auto cleanup=free_drive_off();
      response.message+=cleanup.empty()?"; all six torques verified off; hold still and retry End free drive":"; TORQUE RELEASE UNCONFIRMED: "+cleanup;
      faulted_ = true; healthy_cycles_ = stationary_cycles_ = 0;
      announce(std::string("FREE_DRIVE_FAULT: ")+response.message+"; support the arm");
    }
  }
}
void FeetechSystem::release() noexcept
{
  active_ = false;
  if (port_) for (const auto & c : calibration_) {
    try { port_->set_byte(c.id, 40, 0); }
    catch (const std::exception & e) { RCLCPP_ERROR(logger, "Release ID %d unconfirmed: %s", c.id, e.what()); }
  }
}
return_type FeetechSystem::fault(const std::exception & e)
{
  if (active_ && free_drive_) {
    faulted_ = true; healthy_cycles_ = stationary_cycles_ = 0;
    announce(std::string("FREE_DRIVE_FAULT: ")+e.what()+"; support the arm; no automatic torque enable");
    return return_type::OK;
  }
  if (active_) {
    if (!faulted_) {
      healthy_cycles_ = 0;
      held_commands_ = previous_commands_;
      publish_targets(held_commands_);
      faulted_ = true;
      RCLCPP_ERROR(logger, "Safety HOLD: %s. Movement latched off; leaving torque and existing servo goals unchanged. Correct the cause, then press Stop / hold to recover.", e.what());
      announce(std::string("HOLD: ")+e.what());
      if (pause_publisher_) {
        try {
          control_msgs::msg::SpeedScalingFactor pause; pause.factor = 0;
          pause_publisher_->publish(pause);
        } catch (const std::exception & error) {
          RCLCPP_ERROR(logger, "Could not publish trajectory pause: %s; motor writes remain blocked", error.what());
        }
      }
    }
    healthy_cycles_ = 0;
    // Returning ERROR would make controller_manager deactivate the hardware
    // and release a gravity-loaded arm. Stay readable but never write new goals.
    return return_type::OK;
  }
  RCLCPP_ERROR(logger, "Hardware fault: %s. Releasing torque; recovery requires reconfiguration.", e.what());
  faulted_ = true; release(); return return_type::ERROR;
}
void FeetechSystem::publish_targets(const std::vector<double> & targets)
{
  // ROS/DDS publication may block during reader discovery or backpressure.
  // The control thread only copies preallocated data if the worker is free;
  // otherwise skip this diagnostic sample and retry next cycle.
  if (held_realtime_ && held_realtime_->trylock()) {
    held_realtime_->msg_.header.stamp = safety_node_->get_clock()->now();
    std::copy(targets.begin(), targets.end(), held_realtime_->msg_.position.begin());
    held_realtime_->unlockAndPublish();
  }
}
void FeetechSystem::publish_servo_goals(const rclcpp::Time & stamp)
{
  // Reuse registers 42/43 from the existing read sweep: no extra bus traffic.
  // As with accepted targets, DDS work stays on the publisher worker thread.
  if (goal_realtime_ && goal_realtime_->trylock()) {
    goal_realtime_->msg_.header.stamp = stamp;
    for (size_t i = 0; i < calibration_.size(); ++i) {
      const auto & c = calibration_[i];
      // Observation only: a stale saved goal before activation may be outside
      // operating limits. Do not clamp it or turn diagnostics into a fault.
      goal_realtime_->msg_.position[i] = (goal_ticks_[i]-c.zero)*radians_per_tick*c.direction;
    }
    goal_realtime_->unlockAndPublish();
  }
}
void FeetechSystem::announce(const std::string & message)
{
  try {
    if (safety_status_) { std_msgs::msg::String status; status.data = message; safety_status_->publish(status); }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(logger, "Could not publish safety status: %s", error.what());
  }
}
CallbackReturn FeetechSystem::on_deactivate(const rclcpp_lifecycle::State &)
{ release(); return CallbackReturn::SUCCESS; }
CallbackReturn FeetechSystem::on_cleanup(const rclcpp_lifecycle::State &)
{ release(); port_.reset(); return CallbackReturn::SUCCESS; }
CallbackReturn FeetechSystem::on_error(const rclcpp_lifecycle::State &)
{ faulted_ = true; release(); port_.reset(); return CallbackReturn::SUCCESS; }
return_type FeetechSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_) return faulted_ ? return_type::ERROR : return_type::OK;
  try {
    const auto previous_positions = positions_;
    sample(!free_drive_);
    bool healthy = true;
    for (size_t i=0; i<temperatures_.size(); ++i) healthy = healthy && temperatures_[i] < 60 && hot_counts_[i] == 0;
    healthy_cycles_ = healthy ? std::min(4, healthy_cycles_+1) : 0;
    bool stationary = true;
    for (size_t i=0; i<positions_.size(); ++i)
      stationary = stationary && std::abs(positions_[i]-previous_positions[i]) <= 2*radians_per_tick;
    stationary_cycles_ = stationary ? std::min(4, stationary_cycles_+1) : 0;
    if (free_drive_) publish_targets(positions_);
    else if (faulted_) publish_targets(held_commands_);
    missed_reads_ = 0;
    if (safety_executor_) safety_executor_->spin_some(std::chrono::nanoseconds(0));
    return return_type::OK;
  } catch (const CommunicationMiss & e) {
    // Owner request (December 9): one lost packet must not cancel a run. Keep the
    // previous positions; feedback age is still enforced by write(), and the
    // max_missed_reads_-th consecutive miss holds the arm as before.
    if (++missed_reads_ < max_missed_reads_) {
      const auto now = std::chrono::steady_clock::now();
      if (std::chrono::duration<double>(now - last_miss_warning_).count() >= 1.0) {
        RCLCPP_WARN(logger, "Skipped feedback sweep %d/%d: %s", missed_reads_, max_missed_reads_, e.what());
        last_miss_warning_ = now;
      }
      if (safety_executor_) safety_executor_->spin_some(std::chrono::nanoseconds(0));
      return return_type::OK;
    }
    const auto result = fault(std::runtime_error(std::string(e.what()) + " (" + std::to_string(missed_reads_) + " consecutive)"));
    if (safety_executor_) safety_executor_->spin_some(std::chrono::nanoseconds(0));
    return result;
  } catch (const std::exception & e) {
    const auto result = fault(e);
    if (safety_executor_) safety_executor_->spin_some(std::chrono::nanoseconds(0));
    return result;
  }
}
return_type FeetechSystem::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (active_ && free_drive_) return return_type::OK; // Never replay controller goals while hand-guiding.
  if (active_ && faulted_) return return_type::OK; // Retain existing powered holds; no automatic recovery.
  if (!active_) return faulted_ ? return_type::ERROR : return_type::OK;
  try {
    const auto written_at = std::chrono::steady_clock::now();
    double age = std::chrono::duration<double>(written_at - last_feedback_).count();
    const double elapsed = std::chrono::duration<double>(written_at - last_write_).count();
    require(age <= max_feedback_age_, "Measured feedback is stale");
    require(std::isfinite(period.seconds()) && period.seconds() > 0 && period.seconds() <= max_feedback_age_,
            "Invalid or stalled control period");
    require(elapsed <= max_feedback_age_, "Actual hardware write interval stalled");
    // Controller sampling can be delayed by read/OS scheduling while the supplied
    // period remains nominal. Check against the real interval too, including
    // cycles with no changed encoder goal; idle time cannot accumulate credit.
    const double command_interval = std::max(period.seconds(), elapsed);
    // Validate the whole request before changing any motor. Limit command
    // progress rather than faulting on a finite, in-range trajectory step.
    // A shared fraction preserves this step's direction across all six joints.
    double fraction = 1.0;
    for (size_t i = 0; i < commands_.size(); ++i) {
      calibration_[i].to_ticks(commands_[i]); // NaN and position limits still fault.
      const double distance = std::abs(commands_[i]-previous_commands_[i]);
      if (distance > 0) fraction = std::min(fraction, calibration_[i].max_velocity*command_interval/distance);
    }
    if (fraction < 1 && std::chrono::duration<double>(written_at-last_rate_warning_).count() >= 2.0) {
      RCLCPP_WARN(logger, "Limiting command step to configured joint speeds (fraction %.3f); continuing with torque on", fraction);
      last_rate_warning_ = written_at;
    }
    auto applied = commands_;
    std::vector<u8> ids, accelerations; std::vector<s16> goals; std::vector<u16> speeds;
    for (size_t i = 0; i < commands_.size(); ++i) {
      const auto & c = calibration_[i];
      applied[i] = previous_commands_[i] + fraction*(commands_[i]-previous_commands_[i]);
      auto target = c.to_ticks(applied[i]);
      // Verify through readback: a dropped broadcast remains different next
      // cycle and is retried. Avoid reissuing an already-held encoder target.
      if (target != goal_ticks_[i]) {
        ids.push_back(c.id); goals.push_back(target); speeds.push_back(speed_); accelerations.push_back(acceleration_);
      }
    }
    if (!ids.empty()) port_->SyncWritePosEx(ids.data(), ids.size(), goals.data(), speeds.data(), accelerations.data());
    previous_commands_ = applied;
    last_write_ = written_at;
    // Stop follows the accepted target even while commands are being limited.
    // DDS work is performed by the realtime publisher's background worker.
    publish_targets(previous_commands_);
    return return_type::OK;
  } catch (const std::exception & e) { return fault(e); }
}
}  // namespace pinchy_hardware
PLUGINLIB_EXPORT_CLASS(pinchy_hardware::FeetechSystem, hardware_interface::SystemInterface)
