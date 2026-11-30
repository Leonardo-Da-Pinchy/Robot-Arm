#include "pinchy_hardware/feetech_system.hpp"
#include <gtest/gtest.h>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <pty.h>
#include <thread>
#include <unistd.h>

using pinchy_hardware::Calibration;
using pinchy_hardware::FeetechSystem;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

// A pseudo-terminal emulates six servos. No test opens a physical USB device.
class Bus
{
public:
  std::string path;
  std::atomic<int> corrupt{0}, syncs{0}, eeprom_writes{0}, torque_off_writes{0};
  std::atomic<int> temperature_spike_id{0}, direct_temperature{-1}, read_requests{0};
  std::atomic<int> spike_temperature{65};
  std::atomic<bool> drop_next_sync{false};
  std::atomic<int> ignore_enable_id{0};
  std::atomic<int> delayed_enable_id{0};
  std::atomic<bool> auto_enable_on_goal{false};
  Bus()
  {
    char name[128]; EXPECT_EQ(openpty(&master_, &slave_, name, nullptr, nullptr), 0); path = name;
    for (int id = 1; id <= 6; ++id) {
      auto & r = regs_[id]; r.fill(0); r[3] = 9; r[4] = 3; r[5] = id;
      r[30] = 1; r[55] = 1; r[62] = 124; r[63] = 33;
      put_word(r, 56, 2050 + id); put_word(r, 42, 3000); // intentionally stale saved goal
    }
    worker_ = std::thread([this] { run(); });
  }
  ~Bus() { stop_ = true; worker_.join(); close(master_); close(slave_); }
  int byte(int id, int address) { std::lock_guard<std::mutex> g(mutex_); return regs_[id][address]; }
  void set(int id, int address, int value)
  { std::lock_guard<std::mutex> g(mutex_); regs_[id][address] = value; }
private:
  using Registers = std::array<unsigned char, 256>;
  int master_, slave_; std::atomic<bool> stop_{false}; std::thread worker_; std::mutex mutex_;
  std::array<Registers, 7> regs_{};
  int pending_enable_id_=0,pending_enable_reads_=0;
  static void put_word(Registers & r, int address, int value)
  { r[address] = value & 255; r[address + 1] = value >> 8; }
  void store(int id, int address, const unsigned char * data, int count)
  {
    if (address < 40) ++eeprom_writes;
    if (address == 40 && count == 1 && data[0] == 0) ++torque_off_writes;
    if (address==40 && count==1 && data[0]==1 && ignore_enable_id==id) { ignore_enable_id=0;return; }
    if (address==40 && count==1 && data[0]==1 && delayed_enable_id==id) {
      delayed_enable_id=0;pending_enable_id_=id;pending_enable_reads_=3;regs_[id][40]=0;return;
    }
    auto & r = regs_[id]; std::copy(data, data + count, r.begin() + address);
    if (auto_enable_on_goal && address<=42 && address+count>43) r[40]=1;
    if (r[40] && ((address <= 42 && address + count > 43) || address == 40)) {
      r[56] = r[42]; r[57] = r[43];
    }
  }
  void reply(int id, const std::vector<unsigned char> & data, int mode)
  {
    if (mode == 4) return; // no reply
    std::vector<unsigned char> packet{255, 255, static_cast<unsigned char>(mode == 2 ? id + 1 : id),
      static_cast<unsigned char>(data.size() + (mode == 3 ? 3 : 2)),
      static_cast<unsigned char>(mode == 5 ? 4 : 0)};
    packet.insert(packet.end(), data.begin(), data.end());
    unsigned char sum = 0; for (size_t i = 2; i < packet.size(); ++i) sum += packet[i];
    packet.push_back(static_cast<unsigned char>(~sum) ^ (mode == 1 ? 1 : 0));
    // Split frames to exercise partial serial reads.
    ::write(master_, packet.data(), 3);
    ::write(master_, packet.data() + 3, packet.size() - 3);
  }
  void run()
  {
    std::vector<unsigned char> buffer;
    while (!stop_) {
      pollfd p{master_, POLLIN, 0}; if (::poll(&p, 1, 10) <= 0) continue;
      unsigned char data[256]; auto n = ::read(master_, data, sizeof(data));
      if (n <= 0) continue; buffer.insert(buffer.end(), data, data + n);
      while (buffer.size() >= 4) {
        if (buffer[0] != 255 || buffer[1] != 255) { buffer.erase(buffer.begin()); continue; }
        size_t size = buffer[3] + 4; if (buffer.size() < size) break;
        std::vector<unsigned char> packet(buffer.begin(), buffer.begin() + size);
        buffer.erase(buffer.begin(), buffer.begin() + size);
        std::lock_guard<std::mutex> g(mutex_);
        int id = packet[2], instruction = packet[4];
        if (id == 254 && instruction == 0x83) {
          if (drop_next_sync.exchange(false)) { ++syncs; continue; }
          int address = packet[5], count = packet[6];
          for (size_t i = 7; i + count < size - 1; i += count + 1)
            store(packet[i], address, &packet[i + 1], count);
          ++syncs; continue;
        }
        if (id < 1 || id > 6) continue;
        int mode = corrupt.exchange(0);
        if (instruction == 2) {
          ++read_requests;
          int address = packet[5], count = packet[6];
          if (id==pending_enable_id_ && address<=40 && address+count>40 && --pending_enable_reads_==0) {
            regs_[id][40]=1;regs_[id][56]=regs_[id][42];regs_[id][57]=regs_[id][43];pending_enable_id_=0;
          }
          std::vector<unsigned char> payload(regs_[id].begin() + address, regs_[id].begin() + address + count);
          if (address <= 63 && address + count > 63 && id == temperature_spike_id.load()) {
            payload[63-address] = spike_temperature.load(); temperature_spike_id = 0;
          } else if (address == 63 && count == 1 && direct_temperature >= 0) {
            payload[0] = direct_temperature.load();
          }
          reply(id, payload, mode);
        } else if (instruction == 3) {
          store(id, packet[5], &packet[6], size - 7); reply(id, {}, mode);
        }
      }
    }
  }
};

hardware_interface::HardwareInfo info(const std::string & path)
{
  hardware_interface::HardwareInfo h; h.name = "TestArm"; h.type = "system";
  h.hardware_parameters = {{"port", path}, {"calibration_confirmed", "true"}, {"motion_enabled", "true"},
    {"timeout_ms", "20"}, {"speed", "100"}, {"acceleration", "5"}, {"torque_limit", "300"},
    {"max_feedback_age", "0.25"}};
  for (int i = 1; i <= 6; ++i) {
    hardware_interface::ComponentInfo j; j.name = "joint_" + std::to_string(i); j.type = "joint";
    hardware_interface::InterfaceInfo position; position.name = "position";
    j.command_interfaces.push_back(position); j.state_interfaces.push_back(position);
    j.parameters = {{"servo_id", std::to_string(i)}, {"zero_tick", "2048"}, {"direction", "1"},
      {"min_tick", "1024"}, {"max_tick", "3072"}, {"min_radians", "-1"},
      {"max_radians", "1"}, {"max_velocity", "0.3"}};
    h.joints.push_back(j);
  }
  return h;
}
const rclcpp_lifecycle::State state;
const rclcpp::Time now(0);
const rclcpp::Duration period = rclcpp::Duration::from_seconds(0.05);

TEST(Calibration, DirectionRoundTripAndLimits)
{
  for (int direction : {-1, 1}) {
    Calibration c{1, 2048, direction, 1024, 3072, -1, 1, 0.3}; c.validate();
    for (double q : {-1.0, -0.5, 0.0, 0.5, 1.0}) EXPECT_NEAR(c.to_radians(c.to_ticks(q)), q, 0.0008);
    EXPECT_THROW(c.to_ticks(NAN), std::runtime_error);
    EXPECT_THROW(c.to_ticks(1.01), std::runtime_error);
    EXPECT_THROW(c.to_radians(0), std::runtime_error);
  }
  Calibration bad{1, 2048, 0, 1024, 3072, -1, 1, 0.3}; EXPECT_THROW(bad.validate(), std::runtime_error);
}
TEST(Hardware, ExplicitCalibrationAndUniqueIDs)
{
  auto h = info("/does/not/exist"); h.hardware_parameters["calibration_confirmed"] = "false";
  FeetechSystem first; EXPECT_EQ(first.on_init(h), CallbackReturn::ERROR);
  h = info("/does/not/exist"); h.hardware_parameters["motion_enabled"] = "false";
  FeetechSystem second; EXPECT_EQ(second.on_init(h), CallbackReturn::ERROR);
  h = info("/does/not/exist"); h.joints[1].parameters["servo_id"] = "1";
  FeetechSystem third; EXPECT_EQ(third.on_init(h), CallbackReturn::ERROR);
}
TEST(Hardware, EstimatedOperatingEnvelopeAccepted)
{
  Bus bus; auto h = info(bus.path);
  h.hardware_parameters["speed"] = "1000";
  h.hardware_parameters["acceleration"] = "64";
  for (auto & joint : h.joints) joint.parameters["max_velocity"] = "1.6081463727875753";
  FeetechSystem hw; EXPECT_EQ(hw.on_init(h), CallbackReturn::SUCCESS);
  Calibration c{1, 2048, 1, 1024, 3072, -1, 1, 1.6081463727875753};
  EXPECT_NO_THROW(c.validate()); c.max_velocity = 1.6181463727875753;
  EXPECT_THROW(c.validate(), std::runtime_error);
}
TEST(Hardware, StartupAtActualPositionSyncAndRelease)
{
  Bus bus; FeetechSystem hw;
  auto h = info(bus.path); h.hardware_parameters["torque_limit"] = "1000";
  ASSERT_EQ(hw.on_init(h), CallbackReturn::SUCCESS);
  auto states = hw.export_state_interfaces(); auto commands = hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  for (int i = 1; i <= 6; ++i) EXPECT_EQ(bus.byte(i, 40), 0);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  for (int i = 1; i <= 6; ++i) EXPECT_EQ(bus.byte(i, 48) + 256 * bus.byte(i, 49), 1000);
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(states[i].get_optional().value(), (i + 3) * 6.283185307179586 / 4096, 1e-9);
    EXPECT_TRUE(commands[i].set_value(states[i].get_optional().value() + 0.005));
  }
  ASSERT_EQ(hw.write(now, period), return_type::OK);
  ASSERT_EQ(hw.read(now, period), return_type::OK);
  EXPECT_GE(bus.syncs, 1); EXPECT_EQ(bus.eeprom_writes, 0);
  for (int i = 0; i < 6; ++i) EXPECT_NEAR(states[i].get_optional().value(), commands[i].get_optional().value(), 0.0008);
  EXPECT_EQ(hw.on_deactivate(state), CallbackReturn::SUCCESS);
  for (int i = 1; i <= 6; ++i) EXPECT_EQ(bus.byte(i, 40), 0);
}
TEST(Hardware, SavedPenPitchBoundsRejectWholeCommandWithoutAnyNewGoal)
{
  constexpr double tick=6.283185307179586/4096.;
  for (double invalid : {-9*tick,1129*tick,-6.283185307179586,6.283185307179586,static_cast<double>(NAN)}) {
    Bus bus;FeetechSystem hw;auto h=info(bus.path);auto & joint=h.joints[5];
    joint.name="pen_pitch";joint.parameters["zero_tick"]="1288";
    joint.parameters["min_tick"]="1280";joint.parameters["max_tick"]="2416";
    joint.parameters["min_radians"]="-0.01227184630308513";
    joint.parameters["max_radians"]="1.7303303287350031";
    ASSERT_EQ(hw.on_init(h),CallbackReturn::SUCCESS);
    auto commands=hw.export_command_interfaces();
    ASSERT_EQ(hw.on_configure(state),CallbackReturn::SUCCESS);
    ASSERT_EQ(hw.on_activate(state),CallbackReturn::SUCCESS);
    std::vector<int> goals;
    for (int id=1;id<=6;++id) goals.push_back(bus.byte(id,42)+256*bus.byte(id,43));
    const int writes=bus.syncs.load();
    ASSERT_TRUE(commands[0].set_value(.01)); // A valid other-axis request must not leak through.
    ASSERT_TRUE(commands[5].set_value(invalid));
    EXPECT_EQ(hw.write(now,period),return_type::OK); // Powered fault holds, rather than dropping torque.
    EXPECT_EQ(bus.syncs.load(),writes);
    ASSERT_TRUE(commands[5].set_value(.5));
    EXPECT_EQ(hw.write(now,period),return_type::OK); // No automatic recovery after an invalid command.
    EXPECT_EQ(bus.syncs.load(),writes);
    for (int id=1;id<=6;++id) {
      EXPECT_EQ(bus.byte(id,42)+256*bus.byte(id,43),goals[id-1]);EXPECT_EQ(bus.byte(id,40),1);
    }
    EXPECT_EQ(hw.on_deactivate(state),CallbackReturn::SUCCESS);
  }
}
TEST(Calibration, SavedPenPitchEndpointsAreBoundedAndNeverWrapped)
{
  constexpr double tick=6.283185307179586/4096.;
  Calibration pitch{6,1288,1,1280,2416,-8*tick,1128*tick,.3};
  EXPECT_NO_THROW(pitch.validate());EXPECT_FALSE(pitch.unwrapped);
  EXPECT_EQ(pitch.to_ticks(pitch.lower),1280);EXPECT_EQ(pitch.to_ticks(pitch.upper),2416);
  for (double invalid : {pitch.lower-tick,pitch.upper+tick,-6.283185307179586,6.283185307179586})
    EXPECT_THROW(pitch.to_ticks(invalid),std::runtime_error);
  EXPECT_THROW(pitch.to_radians(0),std::runtime_error);
  EXPECT_THROW(pitch.to_radians(4095),std::runtime_error);
}
TEST(Hardware, PortOwnershipAndReadOnlyConfigureFailure)
{
  Bus bus; FeetechSystem first, second;
  ASSERT_EQ(first.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  ASSERT_EQ(second.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  ASSERT_EQ(first.on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(second.on_configure(state), CallbackReturn::ERROR);
  EXPECT_EQ(bus.syncs, 0); EXPECT_EQ(bus.eeprom_writes, 0);
}
TEST(Hardware, FeedbackSweepUsesSixTransactionsAndHeldGoalsAreNotResent)
{
  Bus bus; FeetechSystem hw;
  ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  auto commands = hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  const int before = bus.read_requests;
  ASSERT_EQ(hw.read(now, period), return_type::OK);
  EXPECT_EQ(bus.read_requests-before, 6);
  ASSERT_EQ(hw.write(now, period), return_type::OK); EXPECT_EQ(bus.syncs, 0);
  ASSERT_TRUE(commands[0].set_value(commands[0].get_optional().value()+0.0002));
  ASSERT_EQ(hw.write(now, period), return_type::OK); EXPECT_EQ(bus.syncs, 0);
  ASSERT_TRUE(commands[0].set_value(commands[0].get_optional().value()+0.005));
  ASSERT_EQ(hw.write(now, period), return_type::OK);
  ASSERT_EQ(hw.read(now, period), return_type::OK); EXPECT_EQ(bus.syncs, 1);
  ASSERT_EQ(hw.write(now, period), return_type::OK); EXPECT_EQ(bus.syncs, 1);
}
TEST(Hardware, DroppedGroupedGoalIsRetriedUntilReadbackConfirmsIt)
{
  Bus bus; FeetechSystem hw;
  ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  auto commands = hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_TRUE(commands[0].set_value(commands[0].get_optional().value()+0.005));
  bus.drop_next_sync = true;
  ASSERT_EQ(hw.write(now, period), return_type::OK);
  ASSERT_EQ(hw.read(now, period), return_type::OK); EXPECT_EQ(bus.syncs, 1);
  ASSERT_EQ(hw.write(now, period), return_type::OK);
  ASSERT_EQ(hw.read(now, period), return_type::OK); EXPECT_EQ(bus.syncs, 2);
  ASSERT_EQ(hw.write(now, period), return_type::OK); EXPECT_EQ(bus.syncs, 2);
}
TEST(Hardware, IsolatedTemperatureSpikeNeedsTwoAgreeingCoolRechecks)
{
  Bus bus; FeetechSystem hw;
  ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  bus.temperature_spike_id = 6;
  ASSERT_EQ(hw.read(now, period), return_type::OK);
  for (int id = 1; id <= 6; ++id) EXPECT_EQ(bus.byte(id, 40), 1);
  bus.temperature_spike_id = 6; bus.direct_temperature = 40; // block is still 33
  EXPECT_EQ(hw.read(now, period), return_type::OK);
  for (int id = 1; id <= 6; ++id) EXPECT_EQ(bus.byte(id, 40), 1);
}
TEST(Hardware, FourHotCyclesLatchHoldWithoutTorqueReleaseOrAutomaticRecovery)
{
  Bus bus; FeetechSystem hw;
  ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  auto commands = hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  bus.set(6, 63, 70);
  for (int cycle = 0; cycle < 3; ++cycle) ASSERT_EQ(hw.read(now, period), return_type::OK);
  ASSERT_TRUE(commands[0].set_value(commands[0].get_optional().value()+0.005));
  ASSERT_EQ(hw.write(now, period), return_type::OK);
  ASSERT_EQ(hw.read(now, period), return_type::OK); // fourth: latch
  const int sent = bus.syncs;
  ASSERT_TRUE(commands[0].set_value(commands[0].get_optional().value()+0.005));
  ASSERT_EQ(hw.write(now, period), return_type::OK);
  EXPECT_EQ(bus.syncs, sent);
  EXPECT_EQ(bus.torque_off_writes, 0);
  for (int id = 1; id <= 6; ++id) EXPECT_EQ(bus.byte(id, 40), 1);
  bus.set(6, 63, 33);
  ASSERT_EQ(hw.read(now, period), return_type::OK);
  ASSERT_EQ(hw.write(now, period), return_type::OK);
  EXPECT_EQ(bus.syncs, sent); // cooling does not resume commands
  EXPECT_EQ(hw.on_deactivate(state), CallbackReturn::SUCCESS); // explicit shutdown still releases
  for (int id = 1; id <= 6; ++id) EXPECT_EQ(bus.byte(id, 40), 0);
}
TEST(Hardware, CoolSampleResetsConsecutiveHighCounter)
{
  Bus bus; FeetechSystem hw;
  ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  auto commands = hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  for (int repetition = 0; repetition < 2; ++repetition) {
    bus.set(6, 63, 70);
    for (int cycle = 0; cycle < 3; ++cycle) ASSERT_EQ(hw.read(now, period), return_type::OK);
    bus.set(6, 63, 36); ASSERT_EQ(hw.read(now, period), return_type::OK);
  }
  ASSERT_TRUE(commands[0].set_value(commands[0].get_optional().value()+0.005));
  ASSERT_EQ(hw.write(now, period), return_type::OK);
  ASSERT_EQ(hw.read(now, period), return_type::OK);
  EXPECT_EQ(bus.syncs, 1); EXPECT_EQ(bus.torque_off_writes, 0);
}
TEST(Hardware, FourConflicting706036ChecksLatchHoldOnFourthCycle)
{
  Bus bus; FeetechSystem hw;
  ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  auto commands = hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  bus.set(6, 63, 36); bus.direct_temperature = 70; bus.spike_temperature = 70;
  for (int cycle = 0; cycle < 4; ++cycle) {
    bus.temperature_spike_id = 6;
    ASSERT_EQ(hw.read(now, period), return_type::OK);
    ASSERT_TRUE(commands[0].set_value(commands[0].get_optional().value()+0.0016));
    ASSERT_EQ(hw.write(now, period), return_type::OK);
    const int expected = std::min(cycle+1, 3);
    // Grouped writes have no acknowledgement; wait for the emulator worker.
    for (int wait = 0; bus.syncs < expected && wait < 100; ++wait)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    EXPECT_EQ(bus.syncs, expected);
    EXPECT_EQ(bus.torque_off_writes, 0);
  }
}
class PacketFault : public testing::TestWithParam<int> {};
TEST_P(PacketFault, LatchMovementAndPreserveTorque)
{
  Bus bus; FeetechSystem hw;
  ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  bus.corrupt = GetParam();
  EXPECT_EQ(hw.read(now, period), return_type::OK);
  EXPECT_EQ(hw.write(now, period), return_type::OK);
  for (int i = 1; i <= 6; ++i) EXPECT_EQ(bus.byte(i, 40), 1);
  EXPECT_EQ(bus.torque_off_writes, 0); EXPECT_EQ(bus.syncs, 0);
  EXPECT_EQ(hw.on_activate(state), CallbackReturn::ERROR);
}
INSTANTIATE_TEST_SUITE_P(Checks, PacketFault, testing::Values(1, 2, 3, 4, 5));
class HealthFault : public testing::TestWithParam<std::pair<int, int>> {};
TEST_P(HealthFault, RejectUnsafeFeedback)
{
  Bus bus; FeetechSystem hw;
  ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  auto [address, value] = GetParam(); bus.set(3, address, value);
  EXPECT_EQ(hw.read(now, period), return_type::OK);
  EXPECT_EQ(hw.write(now, period), return_type::OK);
  for (int i = 1; i <= 6; ++i) EXPECT_EQ(bus.byte(i, 40), (address == 40 && i == 3) ? 0 : 1);
  EXPECT_EQ(bus.torque_off_writes, 0); EXPECT_EQ(bus.syncs, 0);
}
INSTANTIATE_TEST_SUITE_P(Checks, HealthFault, testing::Values(
  std::make_pair(62, 90), std::make_pair(62, 140),
  std::make_pair(65, 4), std::make_pair(40, 0), std::make_pair(57, 0)));
TEST(Hardware, RejectNaNAndPositionLimitsBeforeGroupWrite)
{
  for (double command : {std::nan(""), 2.0}) {
    Bus bus; FeetechSystem hw;
    ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
    auto commands = hw.export_command_interfaces();
    ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
    ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
    EXPECT_TRUE(commands[0].set_value(command));
    EXPECT_EQ(hw.write(now, period), return_type::OK); EXPECT_EQ(bus.syncs, 0);
    for (int i = 1; i <= 6; ++i) EXPECT_EQ(bus.byte(i, 40), 1);
  }
}
TEST(Hardware, OversizedStepsAreRateLimitedAndContinueWithoutFault)
{
  Bus bus; FeetechSystem hw;
  ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  auto states = hw.export_state_interfaces(); auto commands = hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  double previous = states[0].get_optional().value();
  const double target = previous + 0.3;
  ASSERT_TRUE(commands[0].set_value(target));
  for (int cycle=0; cycle<25; ++cycle) {
    ASSERT_EQ(hw.write(now, period), return_type::OK);
    ASSERT_EQ(hw.read(now, period), return_type::OK);
    const double actual = states[0].get_optional().value();
    EXPECT_GE(actual+0.0008, previous);
    EXPECT_LE(actual-previous, 0.3*period.seconds()+0.001534);
    previous = actual;
  }
  EXPECT_NEAR(previous, target, 0.0008);
  EXPECT_GT(bus.syncs, 1); EXPECT_EQ(bus.torque_off_writes, 0);
  // The limiter did not latch a fault: a later reverse move is accepted too.
  ASSERT_TRUE(commands[0].set_value(target-0.005));
  ASSERT_EQ(hw.write(now, period), return_type::OK);
  ASSERT_EQ(hw.read(now, period), return_type::OK);
  EXPECT_NEAR(states[0].get_optional().value(), target-0.005, 0.0008);
}

TEST(Hardware, StaleFeedbackStopsWithoutWrite)
{
  Bus bus; FeetechSystem hw; auto h = info(bus.path); h.hardware_parameters["max_feedback_age"] = "0.05";
  ASSERT_EQ(hw.on_init(h), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  std::this_thread::sleep_for(std::chrono::milliseconds(65));
  EXPECT_EQ(hw.write(now, period), return_type::OK); EXPECT_EQ(bus.syncs, 0);
  EXPECT_EQ(bus.torque_off_writes, 0);
}
TEST(Hardware, SpeedGuardUsesActualWriteIntervalAfterSchedulingDelay)
{
  Bus bus; FeetechSystem hw;
  ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  auto commands = hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  auto nominal = rclcpp::Duration::from_seconds(0.02);
  ASSERT_EQ(hw.write(now, nominal), return_type::OK);
  std::this_thread::sleep_for(std::chrono::milliseconds(45));
  ASSERT_EQ(hw.read(now, nominal), return_type::OK);
  ASSERT_TRUE(commands[0].set_value(commands[0].get_optional().value()+0.012));
  ASSERT_EQ(hw.write(now, nominal), return_type::OK);
  ASSERT_EQ(hw.read(now, nominal), return_type::OK);
  EXPECT_EQ(bus.syncs, 1); EXPECT_EQ(bus.torque_off_writes, 0);
}

TEST(Calibration, FeedbackAllowanceDoesNotExpandCommands)
{
  Calibration c{1, 2048, 1, 2048, 3072, 0, 1, 0.3}; c.validate();
  EXPECT_NEAR(c.to_radians(2045, 5), -3*6.283185307179586/4096, 1e-12);
  EXPECT_THROW(c.to_radians(2042, 5), std::runtime_error);
  EXPECT_THROW(c.to_ticks(-0.001), std::runtime_error);
}

TEST(Hardware, AdoptPoweredZeroHoldsWithoutTorqueGap)
{
  Bus bus; FeetechSystem hw; auto h = info(bus.path);
  h.hardware_parameters["adopt_zero_hold"] = "true";
  for (auto & joint : h.joints) {
    joint.parameters["min_tick"] = "2048"; joint.parameters["min_radians"] = "0";
  }
  for (int id = 1; id <= 6; ++id) {
    bus.set(id, 40, 1); bus.set(id, 42, 0); bus.set(id, 43, 8);
    bus.set(id, 48, 44); bus.set(id, 49, 1); // RAM torque limit 300
    bus.set(id, 56, 247); bus.set(id, 57, 7); // measured 2039: 9 ticks of settling error
  }
  ASSERT_EQ(hw.on_init(h), CallbackReturn::SUCCESS);
  auto commands = hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  for (const auto & command : commands) EXPECT_DOUBLE_EQ(command.get_optional().value(), 0);
  EXPECT_EQ(bus.torque_off_writes, 0);
  EXPECT_EQ(hw.write(now, period), return_type::OK);
  EXPECT_EQ(hw.read(now, period), return_type::OK);
  EXPECT_EQ(hw.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(bus.torque_off_writes, 6);
}

TEST(Hardware, AdoptLoadedJointSettlingKeepsTrueFeedbackAndZeroGoal)
{
  Bus bus; FeetechSystem hw; auto h = info(bus.path);
  h.hardware_parameters["adopt_zero_hold"] = "true";
  for (auto & joint : h.joints) {
    const int id = std::stoi(joint.parameters.at("servo_id"));
    joint.parameters["startup_tolerance_ticks"] = (id == 2 || id == 3) ? "19" : "10";
    bus.set(id, 40, 1); bus.set(id, 42, 0); bus.set(id, 43, 8);
    bus.set(id, 48, 44); bus.set(id, 49, 1);
    const int measured = (id == 2 || id == 3) ? 2065 : 2048;
    bus.set(id, 56, measured & 255); bus.set(id, 57, measured >> 8);
  }
  ASSERT_EQ(hw.on_init(h), CallbackReturn::SUCCESS);
  auto commands = hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  for (const auto & command : commands) EXPECT_DOUBLE_EQ(command.get_optional().value(), 0);
  EXPECT_EQ(bus.torque_off_writes, 0);
  ASSERT_EQ(hw.read(now, period), return_type::OK);
  auto feedback = hw.export_state_interfaces();
  for (const auto & value : feedback) {
    if (value.get_name() == "shoulder_lift/position" || value.get_name() == "elbow_flex/position")
      EXPECT_NEAR(value.get_optional().value(), 17*6.283185307179586/4096, 1e-12);
  }
}

TEST(Hardware, AdoptRejectsUnknownGoalsWithoutDisablingExternalHolds)
{
  Bus bus; FeetechSystem hw; auto h = info(bus.path);
  h.hardware_parameters["adopt_zero_hold"] = "true";
  for (int id = 1; id <= 6; ++id) {
    bus.set(id, 40, 1); bus.set(id, 56, 0); bus.set(id, 57, 8);
    // The existing stale goal of 3000 is deliberately not a verified zero hold.
  }
  ASSERT_EQ(hw.on_init(h), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw.on_configure(state), CallbackReturn::ERROR);
  EXPECT_EQ(bus.torque_off_writes, 0);
  EXPECT_EQ(bus.syncs, 0);
}

TEST(Hardware, AdoptRejectsTorqueOffBeforeAnyGoalWrite)
{
  Bus bus; FeetechSystem hw; auto h = info(bus.path);
  h.hardware_parameters["adopt_zero_hold"] = "true";
  ASSERT_EQ(hw.on_init(h), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw.on_configure(state), CallbackReturn::ERROR);
  EXPECT_EQ(bus.torque_off_writes, 0); EXPECT_EQ(bus.syncs, 0);
}

TEST(Hardware, FreeDriveRequiresPauseAndRelocksAtMeasuredPoseWithoutOldGoalReplay)
{
  struct Context {
    Context() { int argc=0; char ** argv=nullptr; rclcpp::init(argc,argv); }
    ~Context() { rclcpp::shutdown(); }
  } context;
  Bus bus; FeetechSystem hw;
  ASSERT_EQ(hw.on_init(info(bus.path)), CallbackReturn::SUCCESS);
  auto states=hw.export_state_interfaces(); auto commands=hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  auto node=rclcpp::Node::make_shared("free_drive_adapter_test");
  auto client=node->create_client<std_srvs::srv::SetBool>("/arm_safety/free_drive");
  auto reset=node->create_client<std_srvs::srv::Trigger>("/arm_safety/reset");
  auto publisher=node->create_publisher<control_msgs::msg::JointTrajectoryControllerState>("/arm_controller/controller_state",10);
  rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(node);
  bool paused=false;
  auto cycle=[&]() {
    control_msgs::msg::JointTrajectoryControllerState m; m.speed_scaling_factor=paused ? 0.0 : 1.0; publisher->publish(m);
    EXPECT_EQ(hw.read(now,period), return_type::OK); EXPECT_EQ(hw.write(now,period), return_type::OK);
    executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(5));
  };
  for (int i=0;i<20;++i) cycle();
  auto call=[&](bool enable) {
    auto request=std::make_shared<std_srvs::srv::SetBool::Request>();request->data=enable;
    auto future=client->async_send_request(request);
    auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while (future.wait_for(std::chrono::seconds(0))!=std::future_status::ready && std::chrono::steady_clock::now()<deadline) cycle();
    if (future.wait_for(std::chrono::seconds(0))!=std::future_status::ready) throw std::runtime_error("service timeout");
    return future.get();
  };
  ASSERT_FALSE(call(true)->success); EXPECT_EQ(bus.torque_off_writes,0);
  paused=true; for (int i=0;i<8;++i) cycle();
  ASSERT_TRUE(call(true)->success);
  for (int id=1;id<=6;++id) ASSERT_EQ(bus.byte(id,40),0);
  auto old_syncs=bus.syncs.load();
  // Hand movement changes encoder feedback, not the retained motor goal.
  for (int id=1;id<=6;++id) { int tick=2100+id;bus.set(id,56,tick&255);bus.set(id,57,tick>>8); }
  for (int i=0;i<8;++i) cycle();
  EXPECT_EQ(bus.syncs,old_syncs);
  ASSERT_FALSE(call(false)->success); // old controller commands cannot be re-enabled
  for (int id=1;id<=6;++id) EXPECT_EQ(bus.byte(id,40),0);
  // Moving outside saved bounds while torque-off cannot cause auto relock.
  bus.set(1,56,255);bus.set(1,57,15);cycle();ASSERT_FALSE(call(false)->success);
  for (int id=1;id<=6;++id) EXPECT_EQ(bus.byte(id,40),0);
  bus.set(1,56,2101&255);bus.set(1,57,2101>>8);
  for (int i=0;i<8;++i) cycle();
  for (size_t i=0;i<commands.size();++i) ASSERT_TRUE(commands[i].set_value(states[i].get_optional().value()));
  bus.ignore_enable_id=3;
  auto rejected=call(false);ASSERT_FALSE(rejected->success);
  EXPECT_NE(rejected->message.find("ID 3"),std::string::npos);
  EXPECT_NE(rejected->message.find("all six torques verified off"),std::string::npos);
  for (int id=1;id<=6;++id) EXPECT_EQ(bus.byte(id,40),0);
  for (int i=0;i<8;++i) cycle();
  bus.delayed_enable_id=3;
  ASSERT_TRUE(call(false)->success);
  for (int i=0;i<8;++i) cycle();
  ASSERT_TRUE(call(true)->success);
  for (int i=0;i<8;++i) cycle();
  bus.auto_enable_on_goal=true;
  ASSERT_TRUE(call(false)->success);
  for (int id=1;id<=6;++id) {
    EXPECT_EQ(bus.byte(id,40),1);EXPECT_EQ(bus.byte(id,42)+256*bus.byte(id,43),2100+id);
    EXPECT_EQ(bus.byte(id,56)+256*bus.byte(id,57),2100+id);
  }
  EXPECT_EQ(bus.eeprom_writes,0);
  cycle(); EXPECT_EQ(hw.on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST(Calibration, UnwrappedWristTracksBothSeamsAndRejectsLostTurns)
{
  pinchy_hardware::EncoderTurns turns;turns.anchor(1748);
  for (int native=1748;native>=-528;native-=7) EXPECT_EQ(turns.observe(native),native);
  for (int native=-520;native<=4024;native+=7) EXPECT_EQ(turns.observe(native),native);
  turns.anchor(4000);EXPECT_EQ(turns.observe(4090),4090);EXPECT_EQ(turns.observe(4100),4100);
  EXPECT_THROW(turns.observe(4),std::runtime_error); // native counter reset, do not guess
  EXPECT_THROW(turns.observe(4100),std::runtime_error); // even restored readings cannot silently reanchor
  turns.anchor(1748);EXPECT_THROW(turns.observe(1748+2048),std::runtime_error);
  turns.anchor(1748);EXPECT_THROW(turns.observe(1748+4096),std::runtime_error);
  Calibration c{5,1748,1,-528,4024,-200*M_PI/180.,200*M_PI/180.,.5};c.unwrapped=true;c.validate();
  EXPECT_EQ(c.to_ticks(-200*M_PI/180.),-527);EXPECT_EQ(c.to_ticks(200*M_PI/180.),4023);
  EXPECT_GE(c.to_radians(c.to_ticks(c.lower)),c.lower);EXPECT_LE(c.to_radians(c.to_ticks(c.upper)),c.upper);
  EXPECT_THROW(c.to_ticks(200.1*M_PI/180.),std::runtime_error);
  EXPECT_THROW(c.to_ticks(-200.1*M_PI/180.),std::runtime_error);
  c.unwrapped=false;EXPECT_THROW(c.validate(),std::runtime_error);
}

TEST(Hardware, NativeAbsoluteWristCrossesSeamsAndLimitsWithoutModuloGoalJumps)
{
  Bus bus;FeetechSystem hw;auto h=info(bus.path);h.hardware_parameters["adopt_zero_hold"]="true";
  for (int id=1;id<=6;++id) {
    bus.set(id,40,1);bus.set(id,42,0);bus.set(id,43,8);bus.set(id,56,0);bus.set(id,57,8);
    bus.set(id,48,44);bus.set(id,49,1);
  }
  bus.set(5,18,16);bus.set(5,9,0);bus.set(5,10,0);bus.set(5,11,0);bus.set(5,12,0);
  auto & p=h.joints[4].parameters;p["unwrapped"]="true";p["unwrap_zero_confirmed"]="true";
  h.joints[4].name="wrist_roll";
  p["min_tick"]="-228";p["max_tick"]="4324";p["min_radians"]="-3.490658503988659";p["max_radians"]="3.490658503988659";
  ASSERT_EQ(hw.on_init(h),CallbackReturn::SUCCESS);auto positions=hw.export_state_interfaces();auto commands=hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(state),CallbackReturn::SUCCESS);ASSERT_EQ(hw.on_activate(state),CallbackReturn::SUCCESS);
  for (double target : {-200*M_PI/180.,200*M_PI/180.}) {
    ASSERT_TRUE(commands[4].set_value(target));
    for (int i=0;i<500;++i) {ASSERT_EQ(hw.write(now,period),return_type::OK);ASSERT_EQ(hw.read(now,period),return_type::OK);}
    EXPECT_NEAR(positions[4].get_optional().value(),target,.001);
    int raw=bus.byte(5,42)+256*bus.byte(5,43);int native=(raw&32768)?-(raw&32767):raw;
    EXPECT_EQ(native,target<0 ? -227 : 4323);
  }
  EXPECT_EQ(bus.torque_off_writes,0);EXPECT_EQ(bus.eeprom_writes,0);
  const int previous_syncs=bus.syncs;
  // Native turn count loss is observable even when modulo position is identical.
  bus.set(5,56,227);bus.set(5,57,0);ASSERT_EQ(hw.read(now,period),return_type::OK);
  ASSERT_TRUE(commands[4].set_value(0.0));ASSERT_EQ(hw.write(now,period),return_type::OK);
  EXPECT_EQ(bus.syncs,previous_syncs);EXPECT_EQ(bus.torque_off_writes,0);
  hw.on_deactivate(state);
}
