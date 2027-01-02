#pragma once

#include <chrono>
#include <cstddef>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "config/proto/config.pb.h"
#include "hardware_interface/system_interface.hpp"
#include "robot/action/position_group.h"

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
  hardware_interface::return_type prepare_command_mode_switch(
      const std::vector<std::string>& start, const std::vector<std::string>& stop) override;
  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string>& start, const std::vector<std::string>& stop) override;
  hardware_interface::return_type read(const rclcpp::Time&, const rclcpp::Duration&) override;
  hardware_interface::return_type write(const rclcpp::Time&, const rclcpp::Duration&) override;

 private:
  struct ControlSession;

  struct Joint {
    std::string key;
    hardware_interface::StateInterface::SharedPtr state;
    hardware_interface::CommandInterface::SharedPtr command;
    bool claimed = false;
    bool starting = false;
    unsigned stop_writes_remaining = 0;
    bool awaiting_release = false;
  };

  absl::Status Initialize();
  void PublishPositions();
  void ClearCommands();
  void ResetClaims();
  bool Check(const absl::Status& status);
  bool CheckSession();
  bool CanStart(const std::vector<std::string>& stop) const;
  absl::Status CheckStopCompletion();
  hardware_interface::return_type FinishCycle(const absl::Status& status);
  hardware_interface::CallbackReturn Release();

  std::mutex session_mutex_;
  std::shared_ptr<ControlSession> session_;
  std::optional<std::size_t> prepared_start_;
  config::Config config_;
  std::unique_ptr<robot::action::PositionGroup> group_;
  std::vector<Joint> joints_;
  std::vector<double> targets_;
  bool active_ = false;
  bool profile_mock_ = false;
  std::chrono::steady_clock::time_point read_start_;
  std::optional<double> pending_interval_us_;
  double interval_us_ = 0;
  double duration_us_ = 0;
  double cycles_ = 0;
  double command_batches_ = 0;
};

}  // namespace ros2_control_adapter
