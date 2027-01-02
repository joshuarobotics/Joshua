#include "ros2/control/board_system.h"

#include <algorithm>
#include <atomic>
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

struct BoardSystem::ControlSession {
  static std::shared_ptr<ControlSession> Join() {
    static std::weak_ptr<ControlSession> current;
    static std::mutex mutex;
    std::lock_guard lock(mutex);
    auto session = current.lock();
    if (!session || session->fault) {
      session = std::make_shared<ControlSession>();
      current = session;
    }
    return session;
  }

  std::size_t PrepareSwitch() {
    std::lock_guard lock(mutex);
    if (performing) {
      retired_through = last_prepared;
      performing = false;
    }
    return ++last_prepared;
  }

  bool BeginStart(std::size_t prepared) {
    std::lock_guard lock(mutex);
    if (prepared <= retired_through || fault) return false;
    retired_through = prepared;
    performing = true;
    return true;
  }

  void CancelStart(std::size_t prepared) {
    std::lock_guard lock(mutex);
    if (prepared <= retired_through) return;
    if (performing) fault = true;
    retired_through = last_prepared;
  }

  std::atomic_bool fault{false};

 private:
  std::mutex mutex;
  std::size_t last_prepared = 0;
  std::size_t retired_through = 0;
  bool performing = false;
};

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
  profile_mock_ = board_config->board_type() == robot::board::MOCK;
  if (profile_mock_ && pal_statistics::getRegistry(hardware_interface::DEFAULT_REGISTRY_KEY)) {
    REGISTER_ROS2_CONTROL_INTROSPECTION("interval_us", &interval_us_);
    REGISTER_ROS2_CONTROL_INTROSPECTION("duration_us", &duration_us_);
    REGISTER_ROS2_CONTROL_INTROSPECTION("cycles", &cycles_);
    REGISTER_ROS2_CONTROL_INTROSPECTION("command_batches", &command_batches_);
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
  if (session_) session_->fault = true;
  ClearCommands();
  RCLCPP_ERROR(get_logger(),
               "%s (%s): %s",
               info_.name.c_str(),
               info_.hardware_parameters.at("board_name").c_str(),
               status.ToString().c_str());
  return false;
}

bool BoardSystem::CheckSession() {
  if (!group_) return false;
  if (!session_ || !session_->fault) return true;
  if (active_) {
    ResetClaims();
    if (group_->state() == State::kActive) {
      RCLCPP_ERROR(get_logger(), "%s: disarming after a controller peer fault", info_.name.c_str());
      Check(group_->Disarm());
    }
  }
  return false;
}

void BoardSystem::PublishPositions() {
  for (std::size_t i = 0; i < joints_.size(); ++i)
    set_state(joints_[i].state, group_->positions_rad()[i], true);
}

CallbackReturn BoardSystem::on_configure(const rclcpp_lifecycle::State&) {
  std::lock_guard lock(session_mutex_);
  if (!group_ || group_->state() != State::kClosed) return CallbackReturn::ERROR;
  for (const auto& joint : joints_)
    if (!joint.state || !joint.command) return CallbackReturn::ERROR;
  if (!Check(config::ValidateConfig(config_)) || !Check(group_->Open()))
    return group_->state() == State::kClosed ? CallbackReturn::FAILURE : CallbackReturn::ERROR;
  if (static_cast<std::size_t>(config_.robot().joint_control().joints_size()) > joints_.size())
    session_ = ControlSession::Join();
  PublishPositions();
  ClearCommands();
  return CallbackReturn::SUCCESS;
}

CallbackReturn BoardSystem::on_activate(const rclcpp_lifecycle::State&) {
  std::lock_guard lock(session_mutex_);
  if (!CheckSession() || active_ || group_->state() != State::kInactive)
    return CallbackReturn::ERROR;
  ClearCommands();
  active_ = true;
  return CallbackReturn::SUCCESS;
}

void BoardSystem::ClearCommands() {
  for (auto& joint : joints_)
    if (joint.command) set_command(joint.command, std::numeric_limits<double>::quiet_NaN(), true);
}

void BoardSystem::ResetClaims() {
  if (session_ && prepared_start_) session_->CancelStart(*prepared_start_);
  prepared_start_.reset();
  for (auto& joint : joints_) {
    if (session_ && joint.claimed) session_->fault = true;
    joint.claimed = false;
    joint.starting = false;
    joint.stop_writes_remaining = 0;
    joint.awaiting_release = false;
  }
  active_ = false;
  pending_interval_us_.reset();
  ClearCommands();
}

CallbackReturn BoardSystem::on_deactivate(const rclcpp_lifecycle::State&) {
  std::lock_guard lock(session_mutex_);
  if (!group_) return CallbackReturn::ERROR;
  const auto status = CheckStopCompletion();
  if (!Check(status)) return CallbackReturn::FAILURE;
  ResetClaims();
  return Check(group_->Disarm()) ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

CallbackReturn BoardSystem::Release() {
  std::lock_guard lock(session_mutex_);
  ResetClaims();
  const bool released = !group_ || Check(group_->Close());
  session_.reset();
  return released ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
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

bool BoardSystem::CanStart(const std::vector<std::string>& stop) const {
  for (const auto& joint : joints_) {
    if (joint.awaiting_release && std::find(stop.begin(), stop.end(), joint.key) == stop.end())
      return false;
  }
  return active_ && (!session_ || !session_->fault) &&
         (group_->state() == State::kInactive || group_->state() == State::kActive);
}

absl::Status BoardSystem::CheckStopCompletion() {
  if (group_->state() != State::kInactive) return absl::OkStatus();
  for (const auto& joint : joints_) {
    if (joint.awaiting_release)
      return group_->Inhibit(absl::FailedPreconditionError("Controller stop did not complete"));
  }
  return absl::OkStatus();
}

return_type BoardSystem::prepare_command_mode_switch(const std::vector<std::string>& start,
                                                     const std::vector<std::string>& stop) {
  std::lock_guard lock(session_mutex_);
  prepared_start_.reset();
  bool starting = false;
  for (const auto& joint : joints_) {
    const auto count = std::count(start.begin(), start.end(), joint.key);
    if (count > 1) return return_type::ERROR;
    starting |= count == 1;
  }
  if (starting && !CanStart(stop)) return return_type::ERROR;
  const auto sequence = session_ ? session_->PrepareSwitch() : 0;
  if (starting) prepared_start_ = sequence;
  for (auto& joint : joints_) {
    joint.starting = std::find(start.begin(), start.end(), joint.key) != start.end();
    const bool stopping =
        joint.claimed && std::find(stop.begin(), stop.end(), joint.key) != stop.end();
    joint.stop_writes_remaining = stopping ? 2 : 0;
  }
  return return_type::OK;
}

return_type BoardSystem::perform_command_mode_switch(const std::vector<std::string>& start,
                                                     const std::vector<std::string>& stop) {
  std::lock_guard lock(session_mutex_);
  if (!CheckSession()) return return_type::ERROR;
  const auto prepared = std::exchange(prepared_start_, std::nullopt);
  bool starting = false;
  bool matches = true;
  for (const auto& joint : joints_) {
    const auto count = std::count(start.begin(), start.end(), joint.key);
    starting |= count != 0;
    matches &= count == joint.starting;
  }
  if (starting && (!matches || !prepared || !CanStart(stop) ||
                   (session_ && !session_->BeginStart(*prepared)))) {
    Check(absl::FailedPreconditionError("Controller start has no matching active preparation"));
    return return_type::ERROR;
  }
  bool changed = false;
  bool complete = true;
  for (auto& joint : joints_) {
    joint.stop_writes_remaining = 0;
    const bool claim = starting && joint.starting;
    if (claim || std::find(stop.begin(), stop.end(), joint.key) != stop.end()) {
      joint.claimed = claim;
      joint.awaiting_release = false;
      changed = true;
    }
    complete &= joint.claimed;
  }
  if (!changed) return return_type::OK;
  ClearCommands();
  if (!complete) return Check(group_->Disarm()) ? return_type::OK : return_type::ERROR;
  if (group_->state() == State::kActive) return return_type::OK;
  if (!Check(group_->Arm()) || !CheckSession()) return return_type::ERROR;
  PublishPositions();
  return return_type::OK;
}

return_type BoardSystem::read(const rclcpp::Time&, const rclcpp::Duration&) {
  const auto start = profile_mock_ ? Clock::now() : Clock::time_point{};
  std::lock_guard lock(session_mutex_);
  if (profile_mock_) {
    pending_interval_us_ =
        read_start_ == Clock::time_point{} ? 0 : Microseconds(start - read_start_).count();
    read_start_ = start;
  }
  if (!CheckSession()) return return_type::ERROR;
  const auto status = group_->Read();
  if (!status.ok()) return FinishCycle(status);
  PublishPositions();
  return return_type::OK;
}

return_type BoardSystem::write(const rclcpp::Time&, const rclcpp::Duration&) {
  std::lock_guard lock(session_mutex_);
  if (!CheckSession()) return return_type::ERROR;
  if (group_->state() == State::kInactive) {
    const auto status = CheckStopCompletion();
    if (!status.ok()) return FinishCycle(status);
    pending_interval_us_.reset();
    return return_type::OK;
  }
  if (group_->state() != State::kActive) return return_type::ERROR;
  bool received = false;
  bool missing = false;
  bool expected_stop = true;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    get_command(joints_[i].command, targets_[i], true);
    auto& remaining = joints_[i].stop_writes_remaining;
    if (std::isnan(targets_[i])) {
      missing = true;
      expected_stop &= remaining != 0;
      remaining = 0;
    } else {
      received = true;
      if (remaining) --remaining;
    }
  }
  if (received) {
    ClearCommands();
    if (missing && expected_stop) {
      for (std::size_t i = 0; i < joints_.size(); ++i)
        joints_[i].awaiting_release = std::isnan(targets_[i]);
      return FinishCycle(group_->Disarm());
    }
    const auto status = group_->Write(targets_);
    if (profile_mock_ && status.ok()) ++command_batches_;
    return FinishCycle(status);
  }
  return FinishCycle(absl::OkStatus());
}

return_type BoardSystem::FinishCycle(const absl::Status& status) {
  if (pending_interval_us_) {
    interval_us_ = *pending_interval_us_;
    pending_interval_us_.reset();
    duration_us_ = Microseconds(Clock::now() - read_start_).count();
    ++cycles_;
    if (!status.ok())
      RCLCPP_ERROR(get_logger(),
                   "%s mock cycle failed: cycle=%.0f interval_us=%.3f duration_us=%.3f rate_hz=%u",
                   info_.name.c_str(),
                   cycles_,
                   interval_us_,
                   duration_us_,
                   config_.robot().joint_control().update_rate_hz());
  }
  return Check(status) ? return_type::OK : return_type::ERROR;
}

}  // namespace ros2_control_adapter
