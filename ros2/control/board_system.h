#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "config/validation.h"
#include "hardware_interface/system_interface.hpp"
#include "robot/action/interfaces/actuator_interface.h"
#include "robot/board/interfaces/board_interface.h"

namespace ros2_control_adapter {

class BoardSystem final : public hardware_interface::SystemInterface {
 public:
  ~BoardSystem() override;

  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams& params) override;
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> on_export_state_interfaces()
      override;
  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_command_interfaces()
      override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State&) override;
  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string>& start, const std::vector<std::string>& stop) override;
  hardware_interface::return_type read(const rclcpp::Time&, const rclcpp::Duration&) override;
  hardware_interface::return_type write(const rclcpp::Time&, const rclcpp::Duration&) override;

 private:
  struct Joint {
    config::ResolvedControlJoint binding;
    std::string key;
    hardware_interface::StateInterface::SharedPtr state;
    hardware_interface::CommandInterface::SharedPtr command;
    std::unique_ptr<robot::action::ActuatorInterface> motor;
    robot::action::ActionPacket target;
    double position = 0;
    double initial_position = 0;
  };

  absl::Status Initialize();
  absl::Status Configure();
  absl::Status ReadPositions();
  absl::Status WritePositions();
  void ClearCommands();
  void Disable();
  hardware_interface::CallbackReturn Release();
  hardware_interface::return_type Fault(const absl::Status& status);

  config::Config config_;
  const robot::board::Board* board_config_ = nullptr;
  std::shared_ptr<robot::board::BoardInterface> board_;
  std::vector<Joint> joints_;
  std::size_t enabled_ = 0;
  bool faulted_ = false;
  bool restart_required_ = false;
};

}  // namespace ros2_control_adapter
