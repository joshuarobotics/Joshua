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
#include "robot/action/factory/action_factory.h"
#include "robot/board/factory/board_factory.h"
#include "robot/board/factory/board_resolver.h"
#include "ros2/control/mapping.h"
#include "utils/status_macros.h"

namespace ros2_control_adapter {
namespace {

using hardware_interface::CallbackReturn;
using hardware_interface::CommandInterface;
using hardware_interface::return_type;
using hardware_interface::StateInterface;
using robot::board::BoardFactory;

absl::Status JointError(const std::string& key, const absl::Status& status) {
  return absl::Status(status.code(), key + ": " + std::string(status.message()));
}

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
    if (board_config->board_type() == robot::board::MOCK) {
      if (!absl::SimpleAtod(initial, &joint.initial_position) || joint.initial_position != lower)
        return absl::InvalidArgumentError("Invalid mock initial position for " + joint.key);
    } else if (!initial.empty()) {
      return absl::InvalidArgumentError("Physical joint requires measured feedback: " + joint.key);
    }
    auto* command = joint.target.mutable_joint();
    command->set_joint_name(binding.actuator.actuator_name());
    command->set_position_encoding(robot::action::JointCommand::POSITION_SI);
    command->set_units(robot::action::JointCommand::SI);
    joint.binding = std::move(binding);
  }
  board_config_ = board_config;
  return absl::OkStatus();
}

CallbackReturn BoardSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (board_config_ || !joints_.empty()) return CallbackReturn::ERROR;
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

absl::Status BoardSystem::Configure() {
  ABSL_RETURN_IF_ERROR(config::ValidateConfig(config_));
  ABSL_ASSIGN_OR_RETURN(board_, BoardFactory::OpenExclusive(*board_config_));
  for (auto& joint : joints_) {
    auto motor = robot::action::ActionFactory::CreateMotor(joint.binding.actuator, *board_);
    if (!motor.ok()) return JointError(joint.key, motor.status());
    joint.motor = std::move(*motor);
    if (board_config_->board_type() == robot::board::MOCK) {
      joint.target.mutable_joint()->set_position(joint.initial_position);
      ABSL_RETURN_IF_ERROR(joint.motor->SetTorque(1));
      auto result = joint.motor->SetAction(joint.target);
      result.Update(joint.motor->SetTorque(0));
      if (!result.ok()) return JointError(joint.key, result);
    }
  }
  return ReadPositions();
}

CallbackReturn BoardSystem::on_configure(const rclcpp_lifecycle::State&) {
  if (!board_config_ || board_ || restart_required_) return CallbackReturn::ERROR;
  for (const auto& joint : joints_)
    if (!joint.state || !joint.command) return CallbackReturn::ERROR;
  auto status = Configure();
  if (!status.ok()) {
    RCLCPP_ERROR(get_logger(), "%s: %s", board_config_->name().c_str(), status.ToString().c_str());
    return Release() == CallbackReturn::SUCCESS ? CallbackReturn::FAILURE : CallbackReturn::ERROR;
  }
  faulted_ = false;
  ClearCommands();
  return CallbackReturn::SUCCESS;
}

CallbackReturn BoardSystem::on_activate(const rclcpp_lifecycle::State&) {
  if (!board_ || faulted_ || enabled_ || restart_required_) return CallbackReturn::ERROR;
  ClearCommands();
  for (auto& joint : joints_) {
    const auto result = board_config_->board_type() == robot::board::MOCK
                            ? joint.motor->SetTorque(1)
                            : joint.motor->EnableAtPresentPosition();
    if (!result.ok()) {
      if (absl::IsAborted(result)) restart_required_ = true;
      Fault(JointError(joint.key, result));
      return CallbackReturn::ERROR;
    }
    ++enabled_;
  }
  const auto status = ReadPositions();
  if (status.ok()) return CallbackReturn::SUCCESS;
  Fault(status);
  return CallbackReturn::ERROR;
}

void BoardSystem::ClearCommands() {
  for (auto& joint : joints_)
    if (joint.command) set_command(joint.command, std::numeric_limits<double>::quiet_NaN(), true);
}

void BoardSystem::Disable() {
  ClearCommands();
  while (enabled_) {
    auto& joint = joints_[--enabled_];
    auto status = joint.motor->SetTorque(0);
    if (!status.ok()) {
      restart_required_ = true;
      RCLCPP_ERROR(get_logger(),
                   "%s/%s disable unconfirmed: %s",
                   board_config_->name().c_str(),
                   joint.key.c_str(),
                   status.ToString().c_str());
    }
  }
}

CallbackReturn BoardSystem::on_deactivate(const rclcpp_lifecycle::State&) {
  Disable();
  return restart_required_ ? CallbackReturn::ERROR : CallbackReturn::SUCCESS;
}

CallbackReturn BoardSystem::Release() {
  if (!board_) return restart_required_ ? CallbackReturn::ERROR : CallbackReturn::SUCCESS;
  Disable();
  for (auto& joint : joints_) joint.motor.reset();
  const auto status = BoardFactory::ReleaseExclusive(board_);
  board_.reset();
  if (!status.ok())
    RCLCPP_ERROR(
        get_logger(), "%s cleanup: %s", board_config_->name().c_str(), status.ToString().c_str());
  return !restart_required_ && status.ok() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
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
  for (const auto& joint : joints_) {
    if (!joint.command) return return_type::ERROR;
    if (std::find(stop.begin(), stop.end(), joint.key) != stop.end() ||
        std::find(start.begin(), start.end(), joint.key) != start.end()) {
      ClearCommands();
      break;
    }
  }
  return return_type::OK;
}

return_type BoardSystem::Fault(const absl::Status& status) {
  faulted_ = true;
  RCLCPP_ERROR(get_logger(), "%s: %s", board_config_->name().c_str(), status.ToString().c_str());
  Disable();
  return return_type::ERROR;
}

absl::Status BoardSystem::ReadPositions() {
  for (auto& joint : joints_) {
    const auto value = joint.motor->ReadPositionRadians();
    if (!value.ok()) {
      if (board_config_->board_type() != robot::board::MOCK) restart_required_ = true;
      return JointError(joint.key, value.status());
    }
    joint.position = *value;
  }
  for (const auto& joint : joints_) set_state(joint.state, joint.position, true);
  return absl::OkStatus();
}

return_type BoardSystem::read(const rclcpp::Time&, const rclcpp::Duration&) {
  if (!board_ || faulted_ || restart_required_) return return_type::ERROR;
  const auto status = ReadPositions();
  return status.ok() ? return_type::OK : Fault(status);
}

absl::Status BoardSystem::WritePositions() {
  bool received = false;
  const std::string* missing = nullptr;
  for (auto& joint : joints_) {
    double value;
    get_command(joint.command, value, true);
    if (std::isnan(value)) {
      missing = &joint.key;
      continue;
    }
    joint.target.mutable_joint()->set_position(value);
    const auto status = joint.motor->CheckJointCommand(joint.target.joint());
    if (!status.ok()) return JointError(joint.key, status);
    received = true;
  }
  if (!received) return absl::OkStatus();
  if (missing) return absl::InvalidArgumentError("Missing position command for " + *missing);
  ClearCommands();
  for (auto& joint : joints_) {
    const auto status = joint.motor->SetAction(joint.target);
    if (!status.ok()) return JointError(joint.key, status);
  }
  return absl::OkStatus();
}

return_type BoardSystem::write(const rclcpp::Time&, const rclcpp::Duration&) {
  if (!board_ || faulted_ || restart_required_) return return_type::ERROR;
  if (!enabled_) return return_type::OK;
  const auto status = WritePositions();
  return status.ok() ? return_type::OK : Fault(status);
}

}  // namespace ros2_control_adapter
