// Copyright (c) 2026 BrainCo
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>

#include <gtest/gtest.h>

#include "brainco_hand_driver/brainco_hand_hardware.hpp"

namespace brainco_hand_driver
{
namespace
{
struct TestTransport
{
  bool opened{false};
  bool physical_mode{true};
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
bool BraincoHandApi::ensure_physical_unit_mode(uint8_t) { return transport.physical_mode; }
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

namespace
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class PositionLifecycle : public ::testing::Test
{
protected:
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
  transport.physical_mode = false;
  EXPECT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::ERROR);
  write();
  transport.physical_mode = true;
  transport.feedback_ready = false;
  EXPECT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::ERROR);
  write();
  EXPECT_EQ(transport.writes, 0u);

  transport.feedback_ready = true;
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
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
  info.hardware_parameters["ensure_physical_mode"] = "false";
  configure();
  transport.physical_mode = false;
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
  auto commands = hand.export_command_interfaces();
  commands[2].set_value(std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(write(), return_type::ERROR);
  EXPECT_EQ(transport.writes, 0u);
  commands[2].set_value(0.75);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.last_command[2], 75u);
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
}  // namespace brainco_hand_driver
