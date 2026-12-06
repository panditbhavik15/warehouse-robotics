#include "valtoryn_diff_drive/diff_drive_hardware.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace valtoryn_diff_drive
{

namespace
{
// Bounds for the blocking daemon round trip made in every read()/write().
constexpr int kMinDaemonTimeoutMs = 10;
constexpr int kMaxDaemonTimeoutMs = 2000;
}  // namespace

CallbackReturn DiffDriveHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  // Read hardware parameters from URDF <ros2_control> tag.
  // `mock_hardware` must be given explicitly: silently defaulting to mock
  // would let a physical configuration with a misspelled or missing parameter
  // run as a loopback that reports the commanded velocity as measured.
  auto mock_it = info_.hardware_parameters.find("mock_hardware");
  if (mock_it == info_.hardware_parameters.end())
  {
    RCLCPP_FATAL(
      rclcpp::get_logger("DiffDriveHardware"),
      "Hardware parameter 'mock_hardware' is required (\"true\" for the software "
      "loopback, \"false\" for the drive daemon backend); refusing to guess.");
    return CallbackReturn::ERROR;
  }
  if (mock_it->second == "true" || mock_it->second == "1")
  {
    mock_hardware_ = true;
  }
  else if (mock_it->second == "false" || mock_it->second == "0")
  {
    mock_hardware_ = false;
  }
  else
  {
    RCLCPP_FATAL(
      rclcpp::get_logger("DiffDriveHardware"),
      "Hardware parameter 'mock_hardware' has invalid value '%s' "
      "(expected true/false/1/0).",
      mock_it->second.c_str());
    return CallbackReturn::ERROR;
  }

  auto can_it = info_.hardware_parameters.find("can_interface");
  if (can_it != info_.hardware_parameters.end())
  {
    can_interface_ = can_it->second;
  }

  // Physical backend via the Valtoryn drive daemon (ADR-014): the daemon
  // owns the CAN bus; this component is a thin TCP client. Physical mode
  // without a daemon URL still fails closed — raw CAN is not implemented.
  auto url_it = info_.hardware_parameters.find("drive_daemon_url");
  if (url_it != info_.hardware_parameters.end() && !url_it->second.empty())
  {
    drive_daemon_url_ = url_it->second;
  }
  // The daemon round trip runs inside the control cycle (read and write), so
  // the timeout must stay small: a slow reply stalls every controller. An
  // invalid value is an error, never silently replaced by a default.
  auto timeout_it = info_.hardware_parameters.find("daemon_timeout_ms");
  if (timeout_it != info_.hardware_parameters.end())
  {
    try
    {
      std::size_t parsed_chars = 0;
      daemon_timeout_ms_ = std::stoi(timeout_it->second, &parsed_chars);
      if (parsed_chars != timeout_it->second.size())
      {
        throw std::invalid_argument("trailing characters");
      }
    }
    catch (const std::exception &)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("DiffDriveHardware"),
        "Hardware parameter 'daemon_timeout_ms' has invalid value '%s' "
        "(expected an integer number of milliseconds).",
        timeout_it->second.c_str());
      return CallbackReturn::ERROR;
    }
    if (daemon_timeout_ms_ < kMinDaemonTimeoutMs || daemon_timeout_ms_ > kMaxDaemonTimeoutMs)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("DiffDriveHardware"),
        "Hardware parameter 'daemon_timeout_ms' = %d is out of range [%d, %d] ms.",
        daemon_timeout_ms_, kMinDaemonTimeoutMs, kMaxDaemonTimeoutMs);
      return CallbackReturn::ERROR;
    }
  }
  physical_daemon_mode_ = !mock_hardware_;
  if (physical_daemon_mode_ && drive_daemon_url_.empty())
  {
    RCLCPP_FATAL(
      rclcpp::get_logger("DiffDriveHardware"),
      "Physical backend requires <param name=\"drive_daemon_url\"> "
      "(e.g. tcp://127.0.0.1:7700) for the Valtoryn drive daemon. "
      "Raw CAN access is not implemented; set mock_hardware=true for "
      "software loopback or use gz_ros2_control for Gazebo.");
    return CallbackReturn::ERROR;
  }

  if (info_.joints.empty())
  {
    RCLCPP_FATAL(
      rclcpp::get_logger("DiffDriveHardware"),
      "No joints configured in <ros2_control> description.");
    return CallbackReturn::ERROR;
  }

  joint_names_.clear();
  std::set<std::string> unique_names;

  for (const auto & joint : info_.joints)
  {
    if (!unique_names.insert(joint.name).second)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("DiffDriveHardware"),
        "Duplicate joint name '%s' in <ros2_control> description.", joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    // Validate command interface: exactly one velocity command interface required
    if (joint.command_interfaces.size() != 1)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("DiffDriveHardware"),
        "Joint '%s' has %zu command interfaces found. Exactly 1 expected.",
        joint.name.c_str(), joint.command_interfaces.size());
      return CallbackReturn::ERROR;
    }
    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("DiffDriveHardware"),
        "Joint '%s' command interface '%s' found. '%s' expected.", joint.name.c_str(),
        joint.command_interfaces[0].name.c_str(), hardware_interface::HW_IF_VELOCITY);
      return CallbackReturn::ERROR;
    }

    // Validate state interfaces: must provide both position and velocity
    bool has_position = false;
    bool has_velocity = false;
    for (const auto & si : joint.state_interfaces)
    {
      if (si.name == hardware_interface::HW_IF_POSITION)
      {
        has_position = true;
      }
      else if (si.name == hardware_interface::HW_IF_VELOCITY)
      {
        has_velocity = true;
      }
    }

    if (!has_position || !has_velocity)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("DiffDriveHardware"),
        "Joint '%s' missing required state interface(s) (has_position=%s, has_velocity=%s).",
        joint.name.c_str(), has_position ? "true" : "false", has_velocity ? "true" : "false");
      return CallbackReturn::ERROR;
    }

    joint_names_.push_back(joint.name);
  }

  hw_commands_.assign(joint_names_.size(), 0.0);
  hw_positions_.assign(joint_names_.size(), 0.0);
  hw_velocities_.assign(joint_names_.size(), 0.0);

  RCLCPP_INFO(
    rclcpp::get_logger("DiffDriveHardware"),
    "Initialized DiffDriveHardware with %zu joints (mock: %s, CAN: %s)",
    joint_names_.size(), mock_hardware_ ? "true" : "false", can_interface_.c_str());

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DiffDriveHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    state_interfaces.emplace_back(
      joint_names_[i], hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
    state_interfaces.emplace_back(
      joint_names_[i], hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> DiffDriveHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    command_interfaces.emplace_back(
      joint_names_[i], hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]);
  }
  return command_interfaces;
}

CallbackReturn DiffDriveHardware::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (physical_daemon_mode_)
  {
    try
    {
      daemon_client_.connect(drive_daemon_url_, daemon_timeout_ms_);
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR(
        rclcpp::get_logger("DiffDriveHardware"),
        "Drive daemon connect failed: %s", e.what());
      return CallbackReturn::ERROR;
    }
    if (!daemon_client_.enable())
    {
      RCLCPP_ERROR(
        rclcpp::get_logger("DiffDriveHardware"),
        "Drive daemon enable sequence failed; drives not in operation_enabled.");
      daemon_client_.disconnect();
      return CallbackReturn::ERROR;
    }
    last_feedback_.assign(joint_names_.size(), JointFeedback{});
    daemon_activated_ = true;
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      hw_commands_[i] = 0.0;
      hw_velocities_[i] = 0.0;
    }
    RCLCPP_INFO(
      rclcpp::get_logger("DiffDriveHardware"),
      "DiffDriveHardware activated (physical via drive daemon %s)",
      drive_daemon_url_.c_str());
    return CallbackReturn::SUCCESS;
  }

  if (!mock_hardware_)
  {
    RCLCPP_FATAL(
      rclcpp::get_logger("DiffDriveHardware"),
      "Cannot activate DiffDriveHardware: no valid backend configured.");
    return CallbackReturn::ERROR;
  }

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    hw_commands_[i] = 0.0;
    hw_velocities_[i] = 0.0;
  }
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveHardware"), "DiffDriveHardware activated");
  return CallbackReturn::SUCCESS;
}

CallbackReturn DiffDriveHardware::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (daemon_activated_)
  {
    daemon_client_.disable();
    daemon_client_.disconnect();
    daemon_activated_ = false;
  }
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    hw_commands_[i] = 0.0;
    hw_velocities_[i] = 0.0;
  }
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveHardware"), "DiffDriveHardware deactivated");
  return CallbackReturn::SUCCESS;
}

CallbackReturn DiffDriveHardware::on_error(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Fail closed: drop the daemon link so no further commands can be sent.
  if (daemon_activated_)
  {
    daemon_client_.disable();
    daemon_client_.disconnect();
    daemon_activated_ = false;
  }
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    hw_commands_[i] = 0.0;
    hw_velocities_[i] = 0.0;
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type DiffDriveHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (physical_daemon_mode_)
  {
    if (!daemon_activated_) return hardware_interface::return_type::ERROR;
    if (!daemon_client_.read_state(joint_names_, last_feedback_))
    {
      return hardware_interface::return_type::ERROR;
    }
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      hw_positions_[i] = last_feedback_[i].position;
      hw_velocities_[i] = last_feedback_[i].velocity;
      if (last_feedback_[i].fault)
      {
        return hardware_interface::return_type::ERROR;
      }
    }
    return hardware_interface::return_type::OK;
  }

  if (!mock_hardware_)
  {
    return hardware_interface::return_type::ERROR;
  }

  double dt = period.seconds();
  if (std::isfinite(dt) && dt > 0.0)
  {
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      if (std::isfinite(hw_velocities_[i]))
      {
        hw_positions_[i] += hw_velocities_[i] * dt;
      }
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DiffDriveHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (physical_daemon_mode_)
  {
    if (!daemon_activated_) return hardware_interface::return_type::ERROR;
    // Clamp non-finite commands to zero — the daemon is the authority on
    // limits, but NaN must never reach the wire.
    std::vector<double> cmds(joint_names_.size(), 0.0);
    bool faulted = false;
    for (size_t i = 0; i < last_feedback_.size() && i < joint_names_.size(); ++i)
    {
      faulted = faulted || last_feedback_[i].fault;
    }
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      // After a drive fault only zero setpoints are sent, whatever the
      // controller requested (the fault is reported via ERROR below).
      cmds[i] = (!faulted && std::isfinite(hw_commands_[i])) ? hw_commands_[i] : 0.0;
    }
    if (!daemon_client_.command(joint_names_, cmds, last_feedback_))
    {
      return hardware_interface::return_type::ERROR;
    }
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      hw_positions_[i] = last_feedback_[i].position;
      hw_velocities_[i] = last_feedback_[i].velocity;
      if (last_feedback_[i].fault)
      {
        return hardware_interface::return_type::ERROR;
      }
    }
    return hardware_interface::return_type::OK;
  }

  if (!mock_hardware_)
  {
    return hardware_interface::return_type::ERROR;
  }

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    if (std::isfinite(hw_commands_[i]))
    {
      hw_velocities_[i] = hw_commands_[i];
    }
    else
    {
      hw_velocities_[i] = 0.0;
    }
  }

  return hardware_interface::return_type::OK;
}

}  // namespace valtoryn_diff_drive

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  valtoryn_diff_drive::DiffDriveHardware, hardware_interface::SystemInterface)

