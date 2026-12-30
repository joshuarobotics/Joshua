#include "ros2/control/board_system.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <system_error>
#include <utility>

#include "absl/status/status.h"
#include "absl/strings/numbers.h"
#include "config/config_utils.h"
#include "config/validation.h"
#include "hardware_interface/introspection.hpp"
#include "robot/board/factory/board_resolver.h"
#include "ros2/control/mapping.h"
#include "utils/status_macros.h"

namespace ros2_control_adapter {
namespace {

using hardware_interface::CallbackReturn;
using hardware_interface::CommandInterface;
using hardware_interface::return_type;
using hardware_interface::StateInterface;
using robot::action::PositionGroup;
using State = PositionGroup::State;
using Clock = std::chrono::steady_clock;
using Microseconds = std::chrono::duration<double, std::micro>;

}  // namespace

BoardSystem::~BoardSystem() {
  Release();
}

absl::Status BoardSystem::Initialize() {
  const char* path = std::getenv("JOSHUA_CONTROL_CONFIG");
  std::error_code error;
  if (!path || !std::filesystem::path(path).is_absolute() ||
      !std::filesystem::is_regular_file(path, error))
    return absl::InvalidArgumentError(
        "JOSHUA_CONTROL_CONFIG requires an absolute preset file path");
  ABSL_ASSIGN_OR_RETURN(config_, config::config_util::LoadConfig(path));
  ABSL_ASSIGN_OR_RETURN(auto bindings, ResolveBoardJoints(config_, info_));
  ABSL_ASSIGN_OR_RETURN(
      const auto* board_config,
      robot::board::ResolveBoardConfig(
          config_.robot().boards(), info_.name, info_.hardware_parameters.at("board_name")));
  std::vector<PositionGroup::Binding> motors;
  for (std::size_t i = 0; i < bindings.size(); ++i) {
    auto& binding = bindings[i];
    auto& joint = joints_.emplace_back();
    const auto& name = config::ModelJointName(binding.actuator);
    joint.key = name + "/position";
    const auto& limits = binding.capabilities.position_limits;
    const auto soft = info_.soft_limits.find(name);
    double lower = limits.lower_rad;
    if (soft != info_.soft_limits.end()) {
      lower = soft->second.min_position;
      if (!(limits.lower_rad <= lower && lower <= soft->second.max_position &&
            soft->second.max_position <= limits.upper_rad))
        return absl::InvalidArgumentError("Incompatible soft limits for " + joint.key);
    }
    const auto& initial = info_.joints[i].state_interfaces.front().initial_value;
    double initial_position = 0;
    if (board_config->board_type() == robot::board::MOCK) {
      if (!absl::SimpleAtod(initial, &initial_position) || initial_position != lower)
        return absl::InvalidArgumentError("Invalid mock initial position for " + joint.key);
    } else if (!initial.empty()) {
      return absl::InvalidArgumentError("Physical joint requires measured feedback: " + joint.key);
    }
    motors.push_back({std::move(binding.actuator), initial_position});
  }
  targets_.resize(motors.size());
  const auto period =
      std::chrono::nanoseconds(1000000000 / config_.robot().joint_control().update_rate_hz());
  group_ = std::make_unique<PositionGroup>(*board_config, std::move(motors), period);
  profile_mock_ = board_config->board_type() == robot::board::MOCK &&
                  pal_statistics::getRegistry(hardware_interface::DEFAULT_REGISTRY_KEY) != nullptr;
  if (profile_mock_) {
    REGISTER_ROS2_CONTROL_INTROSPECTION("interval_us", &interval_us_);
    REGISTER_ROS2_CONTROL_INTROSPECTION("duration_us", &duration_us_);
    REGISTER_ROS2_CONTROL_INTROSPECTION("cycles", &cycles_);
  }
  return absl::OkStatus();
}

CallbackReturn BoardSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (group_ || !joints_.empty()) return CallbackReturn::ERROR;
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  const auto status = Initialize();
  if (status.ok()) return CallbackReturn::SUCCESS;
  RCLCPP_ERROR(get_logger(), "%s: %s", info_.name.c_str(), status.ToString().c_str());
  return CallbackReturn::ERROR;
}

std::vector<StateInterface::ConstSharedPtr> BoardSystem::on_export_state_interfaces() {
  SystemInterface::on_export_state_interfaces();
  std::vector<StateInterface::ConstSharedPtr> states;
  for (auto& joint : joints_) {
    joint.state = get_state_interface_handle(joint.key);
    states.push_back(joint.state);
  }
  return states;
}

std::vector<CommandInterface::SharedPtr> BoardSystem::on_export_command_interfaces() {
  SystemInterface::on_export_command_interfaces();
  std::vector<CommandInterface::SharedPtr> commands;
  for (auto& joint : joints_) {
    joint.command = get_command_interface_handle(joint.key);
    commands.push_back(joint.command);
  }
  return commands;
}

bool BoardSystem::Check(const absl::Status& status) {
  if (status.ok()) return true;
  ClearCommands();
  RCLCPP_ERROR(get_logger(),
               "%s (%s): %s",
               info_.name.c_str(),
               info_.hardware_parameters.at("board_name").c_str(),
               status.ToString().c_str());
  return false;
}

void BoardSystem::PublishPositions() {
  for (std::size_t i = 0; i < joints_.size(); ++i)
    set_state(joints_[i].state, group_->positions_rad()[i], true);
}

CallbackReturn BoardSystem::on_configure(const rclcpp_lifecycle::State&) {
  if (!group_ || group_->state() != State::kClosed) return CallbackReturn::ERROR;
  for (const auto& joint : joints_)
    if (!joint.state || !joint.command) return CallbackReturn::ERROR;
  if (!Check(config::ValidateConfig(config_)) || !Check(group_->Open()))
    return group_->state() == State::kClosed ? CallbackReturn::FAILURE : CallbackReturn::ERROR;
  PublishPositions();
  ClearCommands();
  return CallbackReturn::SUCCESS;
}

CallbackReturn BoardSystem::on_activate(const rclcpp_lifecycle::State&) {
  if (!group_ || active_ || group_->state() != State::kInactive) return CallbackReturn::ERROR;
  ClearCommands();
  active_ = true;
  return CallbackReturn::SUCCESS;
}

void BoardSystem::ClearCommands() {
  for (auto& joint : joints_)
    if (joint.command) set_command(joint.command, std::numeric_limits<double>::quiet_NaN(), true);
}

void BoardSystem::ResetClaims() {
  active_ = false;
  for (auto& joint : joints_) joint.claimed = false;
  ClearCommands();
}

CallbackReturn BoardSystem::on_deactivate(const rclcpp_lifecycle::State&) {
  ResetClaims();
  if (!group_ || !Check(group_->Disarm()) || group_->state() == State::kRestartRequired)
    return CallbackReturn::ERROR;
  return CallbackReturn::SUCCESS;
}

CallbackReturn BoardSystem::Release() {
  ResetClaims();
  return !group_ || Check(group_->Close()) ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

CallbackReturn BoardSystem::on_cleanup(const rclcpp_lifecycle::State&) {
  return Release();
}
CallbackReturn BoardSystem::on_shutdown(const rclcpp_lifecycle::State&) {
  return Release();
}
CallbackReturn BoardSystem::on_error(const rclcpp_lifecycle::State&) {
  return Release();
}

return_type BoardSystem::perform_command_mode_switch(const std::vector<std::string>& start,
                                                     const std::vector<std::string>& stop) {
  if (!group_) return return_type::ERROR;
  bool changed = false;
  bool complete = true;
  for (auto& joint : joints_) {
    const bool starting = std::find(start.begin(), start.end(), joint.key) != start.end();
    if (starting && !active_) return return_type::ERROR;
    if (starting || std::find(stop.begin(), stop.end(), joint.key) != stop.end()) {
      joint.claimed = starting;
      changed = true;
    }
    complete &= joint.claimed;
  }
  if (!changed) return return_type::OK;
  ClearCommands();
  if (!active_) return return_type::OK;
  if (!complete) return Check(group_->Disarm()) ? return_type::OK : return_type::ERROR;
  if (group_->state() == State::kActive) return return_type::OK;
  if (!Check(group_->Arm())) return return_type::ERROR;
  PublishPositions();
  return return_type::OK;
}

return_type BoardSystem::read(const rclcpp::Time&, const rclcpp::Duration&) {
  if (profile_mock_) {
    const auto start = Clock::now();
    if (read_start_ != Clock::time_point{})
      interval_us_ = Microseconds(start - read_start_).count();
    read_start_ = start;
  }
  if (!group_ || !Check(group_->Read())) return return_type::ERROR;
  PublishPositions();
  return return_type::OK;
}

return_type BoardSystem::write(const rclcpp::Time&, const rclcpp::Duration&) {
  if (!group_) return return_type::ERROR;
  if (group_->state() == State::kInactive) return return_type::OK;
  if (group_->state() != State::kActive) return return_type::ERROR;
  bool received = false;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    get_command(joints_[i].command, targets_[i], true);
    received |= !std::isnan(targets_[i]);
  }
  if (received) {
    ClearCommands();
    if (!Check(group_->Write(targets_))) return return_type::ERROR;
  }
  if (profile_mock_ && read_start_ != Clock::time_point{}) {
    duration_us_ = Microseconds(Clock::now() - read_start_).count();
    ++cycles_;
  }
  return return_type::OK;
}

}  // namespace ros2_control_adapter
