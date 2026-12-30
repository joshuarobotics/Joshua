#include "robot/action/position_group.h"

#include <cmath>
#include <string>
#include <utility>

#include "absl/strings/str_cat.h"
#include "robot/action/factory/action_factory.h"
#include "robot/board/factory/board_factory.h"
#include "utils/status_macros.h"

namespace robot::action {
namespace {

absl::Status JointError(const Actuator& actuator, const absl::Status& status) {
  return absl::Status(status.code(),
                      absl::StrCat(actuator.actuator_name(), ": ", status.message()));
}

}  // namespace

PositionGroup::PositionGroup(board::Board board,
                             std::vector<Binding> bindings,
                             Clock::duration period,
                             Clock::time_point (*now)())
    : config_(std::move(board)), positions_rad_(bindings.size()), period_(period), now_(now) {
  for (auto& binding : bindings) {
    auto& joint = joints_.emplace_back();
    joint.binding = std::move(binding);
    auto* command = joint.target.mutable_joint();
    command->set_joint_name(joint.binding.actuator.actuator_name());
    command->set_position_encoding(JointCommand::POSITION_SI);
    command->set_units(JointCommand::SI);
  }
}

PositionGroup::~PositionGroup() {
  Close().IgnoreError();
}

absl::Status PositionGroup::Open() {
  if (state_ != State::kClosed) return absl::FailedPreconditionError("Group cannot be opened");
  if (joints_.empty() || period_ <= Clock::duration::zero())
    return absl::InvalidArgumentError("Expected joints and a positive update period");
  ABSL_ASSIGN_OR_RETURN(board_, board::BoardFactory::OpenExclusive(config_));
  state_ = State::kInactive;
  auto status = Initialize();
  if (!status.ok()) status.Update(Close());
  return status;
}

absl::Status PositionGroup::Initialize() {
  for (auto& joint : joints_) {
    const auto& actuator = joint.binding.actuator;
    auto motor = ActionFactory::CreateMotor(actuator, *board_);
    if (!motor.ok()) return JointError(actuator, motor.status());
    joint.motor = std::move(*motor);
    if (config_.board_type() == board::MOCK) {
      joint.target.mutable_joint()->set_position(joint.binding.mock_initial_rad);
      ABSL_RETURN_IF_ERROR(joint.motor->SetTorque(1));
      auto result = joint.motor->SetAction(joint.target);
      result.Update(joint.motor->SetTorque(0));
      if (!result.ok()) return JointError(actuator, result);
    }
  }
  return Read();
}

absl::Status PositionGroup::Arm() {
  if (state_ != State::kInactive) return absl::FailedPreconditionError("Group cannot be armed");
  for (auto& joint : joints_) {
    const auto status = config_.board_type() == board::MOCK
                            ? joint.motor->SetTorque(1)
                            : joint.motor->EnableAtPresentPosition();
    if (!status.ok())
      return Fault(JointError(joint.binding.actuator, status), absl::IsAborted(status));
    ++enabled_;
  }
  state_ = State::kActive;
  return Read();
}

absl::Status PositionGroup::Read() {
  if (state_ != State::kActive && state_ != State::kInactive)
    return absl::FailedPreconditionError("Group cannot read");
  const auto deadline = now_() + period_;
  for (auto& joint : joints_) {
    const auto value = joint.motor->ReadPositionRadians();
    if (!value.ok() || !std::isfinite(*value)) {
      const auto status = value.ok() ? absl::DataLossError("Non-finite feedback") : value.status();
      return Fault(JointError(joint.binding.actuator, status), config_.board_type() != board::MOCK);
    }
    if (now_() >= deadline)
      return Fault(absl::DeadlineExceededError("Feedback read exceeded one period"));
    joint.sample = *value;
  }
  deadline_ = deadline;
  for (std::size_t i = 0; i < joints_.size(); ++i) positions_rad_[i] = joints_[i].sample;
  return absl::OkStatus();
}

absl::Status PositionGroup::Write(const std::vector<double>& positions_rad) {
  if (state_ != State::kActive) return absl::FailedPreconditionError("Group is not armed");
  if (positions_rad.size() != joints_.size())
    return Fault(absl::InvalidArgumentError("Incomplete position batch"));
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    auto& joint = joints_[i];
    joint.target.mutable_joint()->set_position(positions_rad[i]);
    const auto status = joint.motor->CheckJointCommand(joint.target.joint());
    if (!status.ok()) return Fault(JointError(joint.binding.actuator, status));
  }
  const auto deadline = std::exchange(deadline_, std::nullopt);
  std::size_t completed = 0;
  for (auto& joint : joints_) {
    if (!deadline || now_() >= *deadline)
      return Fault(
          absl::DeadlineExceededError(absl::StrCat("Stale feedback after ", completed, " writes")));
    const auto status = joint.motor->SetAction(joint.target);
    if (!status.ok())
      return Fault(absl::Status(status.code(),
                                absl::StrCat(joint.binding.actuator.actuator_name(),
                                             " write outcome unknown after ",
                                             completed,
                                             " writes: ",
                                             status.message())));
    ++completed;
  }
  if (now_() >= *deadline)
    return Fault(
        absl::DeadlineExceededError(absl::StrCat("Deadline missed after ", completed, " writes")));
  return absl::OkStatus();
}

absl::Status PositionGroup::Inhibit(const absl::Status& cause) {
  if (state_ != State::kInactive && state_ != State::kActive)
    return absl::FailedPreconditionError("Group is not operational");
  return Fault(cause.ok() ? absl::InvalidArgumentError("Inhibition requires a failure") : cause);
}

absl::Status PositionGroup::Fault(const absl::Status& cause, bool restart) {
  const auto attempts = enabled_;
  const auto stop = Disarm();
  state_ = restart || !stop.ok() ? State::kRestartRequired : State::kFaulted;
  return absl::Status(cause.code(),
                      absl::StrCat(cause.message(),
                                   ", group disable attempts=",
                                   attempts,
                                   stop.ok() ? "" : absl::StrCat(", ", stop.message()),
                                   state_ == State::kRestartRequired ? ", restart required" : ""));
}

absl::Status PositionGroup::Disarm() {
  if (state_ == State::kRestartRequired)
    return absl::FailedPreconditionError("Restart required, hardware state unknown");
  deadline_.reset();
  if (state_ == State::kActive) state_ = State::kInactive;
  std::string failed;
  while (enabled_) {
    auto& joint = joints_[--enabled_];
    const auto status = joint.motor->SetTorque(0);
    if (!status.ok()) {
      absl::StrAppend(&failed,
                      failed.empty() ? "" : ", ",
                      joint.binding.actuator.actuator_name(),
                      ": ",
                      status.message());
    }
  }
  if (failed.empty()) return absl::OkStatus();
  state_ = State::kRestartRequired;
  return absl::AbortedError(absl::StrCat("disable unconfirmed, hardware state unknown: ", failed));
}

absl::Status PositionGroup::Close() {
  auto result = Disarm();
  if (board_) {
    for (auto& joint : joints_) joint.motor.reset();
    result.Update(board::BoardFactory::ReleaseExclusive(board_));
    board_.reset();
  }
  state_ = result.ok() ? State::kClosed : State::kRestartRequired;
  return result;
}

}  // namespace robot::action
