// ros2_control hardware-component tests for DiffDriveHardware (QA audit #92).
//
// Mock-backend and configuration-validation only: this test never opens a
// drive-daemon connection and never claims to reach hardware. The daemon
// transport is covered by test_drive_daemon_client.cpp.
#include <chrono>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "valtoryn_diff_drive/diff_drive_hardware.hpp"

namespace
{

using CallbackReturn = valtoryn_diff_drive::CallbackReturn;
using hardware_interface::ComponentInfo;

ComponentInfo make_joint(const std::string & name, bool with_velocity_state = true)
{
  ComponentInfo joint;
  joint.name = name;
  joint.type = "joint";
  hardware_interface::InterfaceInfo command;
  command.name = hardware_interface::HW_IF_VELOCITY;
  command.size = 1;
  command.enable_limits = false;
  joint.command_interfaces.push_back(command);
  hardware_interface::InterfaceInfo position;
  position.name = hardware_interface::HW_IF_POSITION;
  position.size = 1;
  position.enable_limits = false;
  joint.state_interfaces.push_back(position);
  if (with_velocity_state) {
    hardware_interface::InterfaceInfo velocity;
    velocity.name = hardware_interface::HW_IF_VELOCITY;
    velocity.size = 1;
    velocity.enable_limits = false;
    joint.state_interfaces.push_back(velocity);
  }
  return joint;
}

hardware_interface::HardwareComponentInterfaceParams make_params(
  const std::vector<ComponentInfo> & joints,
  const std::string & mock_hardware = "true")
{
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info.name = "valtoryn_diff_drive_test";
  params.hardware_info.type = "system";
  params.hardware_info.joints = joints;
  if (!mock_hardware.empty()) {
    params.hardware_info.hardware_parameters["mock_hardware"] = mock_hardware;
  }
  return params;
}

/// The plugin ignores the previous lifecycle state, so a default State is enough.
rclcpp_lifecycle::State inactive_state()
{
  return rclcpp_lifecycle::State();
}

TEST(DiffDriveHardwareConfig, is_a_system_interface_plugin)
{
  valtoryn_diff_drive::DiffDriveHardware hw;
  EXPECT_NE(dynamic_cast<hardware_interface::SystemInterface *>(&hw), nullptr);
}

TEST(DiffDriveHardwareConfig, refuses_to_start_without_the_mock_hardware_parameter)
{
  valtoryn_diff_drive::DiffDriveHardware hw;
  EXPECT_EQ(hw.on_init(make_params({make_joint("left")}, "")), CallbackReturn::ERROR);
}

TEST(DiffDriveHardwareConfig, refuses_an_unrecognised_mock_hardware_value)
{
  valtoryn_diff_drive::DiffDriveHardware hw;
  EXPECT_EQ(
    hw.on_init(make_params({make_joint("left")}, "yes")), CallbackReturn::ERROR);
}

TEST(DiffDriveHardwareConfig, refuses_a_description_without_joints)
{
  valtoryn_diff_drive::DiffDriveHardware hw;
  EXPECT_EQ(hw.on_init(make_params({})), CallbackReturn::ERROR);
}

TEST(DiffDriveHardwareConfig, refuses_duplicate_joint_names)
{
  valtoryn_diff_drive::DiffDriveHardware hw;
  EXPECT_EQ(
    hw.on_init(make_params({make_joint("left"), make_joint("left")})),
    CallbackReturn::ERROR);
}

TEST(DiffDriveHardwareConfig, refuses_a_joint_without_a_velocity_command_interface)
{
  ComponentInfo joint = make_joint("left");
  joint.command_interfaces.clear();
  hardware_interface::InterfaceInfo position;
  position.name = hardware_interface::HW_IF_POSITION;
  joint.command_interfaces.push_back(position);

  valtoryn_diff_drive::DiffDriveHardware hw;
  EXPECT_EQ(hw.on_init(make_params({joint})), CallbackReturn::ERROR);
}

TEST(DiffDriveHardwareConfig, refuses_a_joint_without_both_state_interfaces)
{
  valtoryn_diff_drive::DiffDriveHardware hw;
  EXPECT_EQ(
    hw.on_init(make_params({make_joint("left", false)})), CallbackReturn::ERROR);
}

TEST(DiffDriveHardwareConfig, refuses_a_malformed_daemon_timeout)
{
  auto params = make_params({make_joint("left")}, "false");
  params.hardware_info.hardware_parameters["daemon_timeout_ms"] = "fast";
  valtoryn_diff_drive::DiffDriveHardware hw;
  EXPECT_EQ(hw.on_init(params), CallbackReturn::ERROR);
}

TEST(DiffDriveHardwareConfig, refuses_an_out_of_range_daemon_timeout)
{
  auto params = make_params({make_joint("left")}, "false");
  params.hardware_info.hardware_parameters["daemon_timeout_ms"] = "1";
  valtoryn_diff_drive::DiffDriveHardware hw;
  EXPECT_EQ(hw.on_init(params), CallbackReturn::ERROR);
}

TEST(DiffDriveHardwareMock, exports_one_velocity_command_and_two_state_interfaces_per_joint)
{
  valtoryn_diff_drive::DiffDriveHardware hw;
  ASSERT_EQ(hw.on_init(make_params({make_joint("left"), make_joint("right")})),
            CallbackReturn::SUCCESS);

  auto commands = hw.export_command_interfaces();
  auto states = hw.export_state_interfaces();
  ASSERT_EQ(commands.size(), 2u);
  ASSERT_EQ(states.size(), 4u);
  EXPECT_EQ(commands[0].get_name(), "left/velocity");
  EXPECT_EQ(commands[1].get_name(), "right/velocity");
  EXPECT_EQ(states[0].get_name(), "left/position");
  EXPECT_EQ(states[1].get_name(), "left/velocity");
}

TEST(DiffDriveHardwareMock, write_then_read_integrates_position_and_copies_velocity)
{
  valtoryn_diff_drive::DiffDriveHardware hw;
  ASSERT_EQ(hw.on_init(make_params({make_joint("left")})), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(inactive_state()), CallbackReturn::SUCCESS);

  auto commands = hw.export_command_interfaces();
  auto states = hw.export_state_interfaces();
  ASSERT_EQ(commands.size(), 1u);
  ASSERT_EQ(states.size(), 2u);

  ASSERT_TRUE(commands[0].set_value(1.0));
  EXPECT_EQ(hw.write(rclcpp::Time(0, 0, RCL_SYSTEM_TIME), rclcpp::Duration::from_seconds(0.5)),
            hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(states[1].get_optional().value(), 1.0);

  EXPECT_EQ(hw.read(rclcpp::Time(0, 0, RCL_SYSTEM_TIME), rclcpp::Duration::from_seconds(0.5)),
            hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(states[0].get_optional().value(), 0.5);
}

TEST(DiffDriveHardwareMock, a_non_finite_command_becomes_zero_velocity)
{
  valtoryn_diff_drive::DiffDriveHardware hw;
  ASSERT_EQ(hw.on_init(make_params({make_joint("left")})), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(inactive_state()), CallbackReturn::SUCCESS);

  auto commands = hw.export_command_interfaces();
  auto states = hw.export_state_interfaces();
  ASSERT_EQ(commands.size(), 1u);
  ASSERT_TRUE(commands[0].set_value(std::numeric_limits<double>::quiet_NaN()));
  ASSERT_EQ(hw.write(rclcpp::Time(0, 0, RCL_SYSTEM_TIME), rclcpp::Duration::from_seconds(0.1)),
            hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(states[1].get_optional().value(), 0.0);
}

TEST(DiffDriveHardwareMock, deactivate_zeroes_commands_and_activation_is_repeatable)
{
  valtoryn_diff_drive::DiffDriveHardware hw;
  ASSERT_EQ(hw.on_init(make_params({make_joint("left")})), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(inactive_state()), CallbackReturn::SUCCESS);
  auto commands = hw.export_command_interfaces();
  ASSERT_TRUE(commands[0].set_value(2.0));

  EXPECT_EQ(hw.on_deactivate(inactive_state()), CallbackReturn::SUCCESS);
  EXPECT_DOUBLE_EQ(commands[0].get_optional().value(), 0.0);
  EXPECT_EQ(hw.on_activate(inactive_state()), CallbackReturn::SUCCESS);
  EXPECT_DOUBLE_EQ(commands[0].get_optional().value(), 0.0);
}

TEST(DiffDriveHardwareMock, read_with_a_zero_period_does_not_move_the_joint)
{
  valtoryn_diff_drive::DiffDriveHardware hw;
  ASSERT_EQ(hw.on_init(make_params({make_joint("left")})), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(inactive_state()), CallbackReturn::SUCCESS);
  auto commands = hw.export_command_interfaces();
  auto states = hw.export_state_interfaces();
  ASSERT_TRUE(commands[0].set_value(1.0));
  ASSERT_EQ(hw.write(rclcpp::Time(0, 0, RCL_SYSTEM_TIME), rclcpp::Duration::from_seconds(0.1)),
            hardware_interface::return_type::OK);

  EXPECT_EQ(
    hw.read(rclcpp::Time(0, 0, RCL_SYSTEM_TIME), rclcpp::Duration::from_seconds(0.0)),
    hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(states[0].get_optional().value(), 0.0);

  // A NaN command must never reach the velocity state either.
  ASSERT_TRUE(commands[0].set_value(std::numeric_limits<double>::quiet_NaN()));
  ASSERT_EQ(hw.write(rclcpp::Time(0, 0, RCL_SYSTEM_TIME), rclcpp::Duration::from_seconds(0.1)),
            hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(states[1].get_optional().value(), 0.0);
}

}  // namespace
