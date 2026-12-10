// Copyright (c) 2026 BrainCo
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "brainco_hand_driver/brainco_hand_hardware.hpp"

namespace revo2_driver
{
namespace
{
struct TestTransport
{
  bool opened{false};
  bool unit_mode_ready{true};
  bool feedback_ready{true};
  std::array<uint16_t, BraincoHandApi::kFingerCount> feedback{{12, 34, 56, 78, 90, 23}};
  std::array<uint16_t, BraincoHandApi::kFingerCount> last_command{};
  size_t writes{0};
};

TestTransport transport;
}  // namespace

// Link the production lifecycle implementation against an in-memory transport.
struct BraincoHandApi::Impl {};
BraincoHandApi::BraincoHandApi() = default;
BraincoHandApi::~BraincoHandApi() = default;
void BraincoHandApi::configure(const DriverConfig &) {}
bool BraincoHandApi::open() { transport.opened = true; return true; }
bool BraincoHandApi::is_open() const { return transport.opened; }
void BraincoHandApi::close() { transport.opened = false; }
std::string brainco_log_level_to_string(BraincoLogLevel) { return "info"; }
std::optional<BraincoHandApi::ConnectionInfo> BraincoHandApi::resolved_connection() const
{
  return std::nullopt;
}
bool BraincoHandApi::fetch_device_info(uint8_t, DeviceInfoData &) const { return true; }
bool BraincoHandApi::ensure_finger_unit_mode(uint8_t, FingerUnitModeSetting)
{
  return transport.unit_mode_ready;
}
std::optional<BraincoHandApi::FingerPositionRange>
BraincoHandApi::get_finger_position_range(uint8_t) const
{
  FingerPositionRange range{};
  range.max_deg.fill(180.0 / std::acos(-1.0));  // One radian, for predictable mapping.
  return range;
}
std::optional<BraincoHandApi::TouchStatus> BraincoHandApi::get_touch_status(uint8_t) const
{
  return std::nullopt;
}
int32_t BraincoHandApi::enable_touch_sensors(uint8_t, uint8_t) { return 0; }
int32_t BraincoHandApi::calibrate_touch_sensors(uint8_t, uint8_t) { return 0; }
bool BraincoHandApi::set_thumb_aux_lock_current(uint8_t, uint16_t) { return true; }
bool BraincoHandApi::set_thumb_aux_max_current(uint8_t, uint16_t) { return true; }
bool BraincoHandApi::set_thumb_aux_protected_current(uint8_t, uint16_t) { return true; }
bool BraincoHandApi::set_thumb_aux_max_speed(uint8_t, uint16_t) { return true; }
bool BraincoHandApi::set_finger_speeds(uint8_t, const int16_t *, size_t) { return true; }
bool BraincoHandApi::set_finger_currents(uint8_t, const int16_t *, size_t) { return true; }
bool BraincoHandApi::set_finger_pwms(uint8_t, const int16_t *, size_t) { return true; }
std::optional<BraincoHandApi::MotorStatus> BraincoHandApi::get_motor_status(uint8_t) const
{
  if (!transport.feedback_ready) {
    return std::nullopt;
  }
  MotorStatus status{};
  status.positions = transport.feedback;
  return status;
}

bool BraincoHandApi::set_finger_positions_and_durations(
  uint8_t, const uint16_t * positions, const uint16_t *, size_t count)
{
  if (count != transport.last_command.size()) {
    return false;
  }
  std::copy_n(positions, count, transport.last_command.begin());
  ++transport.writes;
  return true;
}

bool BraincoHandApi::set_finger_positions_and_velocities(
  uint8_t slave_id, const uint16_t * positions, const uint16_t * velocities, size_t count)
{
  return set_finger_positions_and_durations(slave_id, positions, velocities, count);
}

namespace
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class PositionLifecycle : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    transport = TestTransport{};
    info.hardware_parameters["position_state_scale"] = "0.01";
    info.hardware_parameters["position_command_scale"] = "100";
    for (size_t i = 0; i < BraincoHandApi::kFingerCount; ++i) {
      hardware_interface::ComponentInfo joint;
      joint.name = "finger_" + std::to_string(i);
      hardware_interface::InterfaceInfo position;
      position.name = hardware_interface::HW_IF_POSITION;
      hardware_interface::InterfaceInfo velocity;
      velocity.name = hardware_interface::HW_IF_VELOCITY;
      joint.state_interfaces = {position, velocity};
      joint.command_interfaces = {position};
      info.joints.push_back(joint);
    }
  }

  void configure()
  {
    ASSERT_EQ(hand.on_init(info), CallbackReturn::SUCCESS);
    ASSERT_EQ(hand.on_configure(lifecycle_state), CallbackReturn::SUCCESS);
  }

  void claim_position_controller()
  {
    std::vector<std::string> interfaces;
    for (const auto & joint : info.joints) {
      interfaces.push_back(joint.name + "/position");
    }
    ASSERT_EQ(hand.perform_command_mode_switch(interfaces, {}), return_type::OK);
  }

  return_type write()
  {
    return hand.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01));
  }

  hardware_interface::HardwareInfo info;
  BraincoHandHardware hand;
  rclcpp_lifecycle::State lifecycle_state;
};

TEST_F(PositionLifecycle, RechecksModeAndFeedbackAfterFailedActivation)
{
  configure();
  transport.unit_mode_ready = false;
  EXPECT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::ERROR);
  write();
  transport.unit_mode_ready = true;
  transport.feedback_ready = false;
  EXPECT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::ERROR);
  write();
  EXPECT_EQ(transport.writes, 0u);

  transport.feedback_ready = true;
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.writes, 0u);  // Activation alone must not send commands.
  claim_position_controller();
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.last_command, transport.feedback);
  EXPECT_EQ(hand.on_deactivate(lifecycle_state), CallbackReturn::SUCCESS);
  transport.feedback.fill(350);
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.last_command, transport.feedback);
}

TEST_F(PositionLifecycle, KeepsExplicitUnitOverrideAndRejectsNonFiniteCommands)
{
  info.hardware_parameters["finger_unit_mode"] = "keep_current";
  configure();
  transport.unit_mode_ready = false;
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
  claim_position_controller();
  auto commands = hand.export_command_interfaces();
  (void)commands[4].set_value(std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(write(), return_type::ERROR);
  EXPECT_EQ(transport.writes, 0u);
  (void)commands[4].set_value(0.75);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.last_command[2], 750u);
}

TEST_F(PositionLifecycle, RejectsWrongJointCount)
{
  info.joints.push_back(info.joints.back());
  EXPECT_EQ(hand.on_init(info), CallbackReturn::ERROR);
  info.joints.resize(5);
  EXPECT_EQ(hand.on_init(info), CallbackReturn::ERROR);
}

TEST_F(PositionLifecycle, RejectsInvalidScalesAndLimits)
{
  info.hardware_parameters["position_command_scale"] = "nan";
  EXPECT_EQ(hand.on_init(info), CallbackReturn::ERROR);
  info.hardware_parameters["position_command_scale"] = "100";
  info.hardware_parameters["position_device_max"] = "99999";
  EXPECT_EQ(hand.on_init(info), CallbackReturn::ERROR);
}
}  // namespace
}  // namespace revo2_driver
