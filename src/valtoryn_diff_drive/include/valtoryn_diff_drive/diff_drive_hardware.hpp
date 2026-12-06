#ifndef VALTORYN_DIFF_DRIVE__DIFF_DRIVE_HARDWARE_HPP_
#define VALTORYN_DIFF_DRIVE__DIFF_DRIVE_HARDWARE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "drive_daemon_client.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace valtoryn_diff_drive
{
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class DiffDriveHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SMART_PTR_DEFINITIONS(DiffDriveHardware)

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Joint state and command storage
  std::vector<double> hw_commands_;
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;

  // Parameters
  bool mock_hardware_{true};
  bool physical_daemon_mode_{false};
  std::string can_interface_{"can0"};
  std::string drive_daemon_url_{"tcp://127.0.0.1:7700"};
  int daemon_timeout_ms_{100};  // blocking round trip inside the control cycle
  std::vector<std::string> joint_names_;

  // Physical backend state (drive daemon over TCP, ADR-014)
  DriveDaemonClient daemon_client_;
  std::vector<JointFeedback> last_feedback_;
  bool daemon_activated_{false};
};

}  // namespace valtoryn_diff_drive

#endif  // VALTORYN_DIFF_DRIVE__DIFF_DRIVE_HARDWARE_HPP_

