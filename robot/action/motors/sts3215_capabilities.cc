#include "robot/action/motors/sts3215_capabilities.h"

#include <cmath>

#include "robot/action/motors/position_units.h"
#include "robot/board/factory/board_resolver.h"
#include "utils/status_macros.h"

namespace robot::action::internal {
namespace {

absl::Status ValidateIdlePosition(const Actuator& actuator) {
  if (!IsSts3215SingleTurnPosition(actuator.sts3215_config().idle_position()))
    return absl::InvalidArgumentError(
        "Actuator " + actuator.actuator_name() +
        " requires a finite sts3215_config.idle_position in [0, 4095] ticks");
  return absl::OkStatus();
}

bool HasSingleTurnLimits(const Actuator& actuator) {
  const auto lower = actuator.operational_lower_limit();
  const auto upper = actuator.operational_upper_limit();
  return IsSts3215SingleTurnPosition(lower) && lower < upper && IsSts3215SingleTurnPosition(upper);
}

bool MatchesServo(const Sts3215Config& sts, const board::Channel& channel) {
  return !sts.servo_id() || sts.servo_id() == channel.servo_bus().servo_id();
}

bool HasValidMoveSpeed(const Sts3215Config& sts) {
  return sts.move_speed() <= 32767 && (!sts.hold_position_on_enable() || sts.move_speed() > 0);
}

}  // namespace

absl::StatusOr<JointCapabilities> ResolveSts3215Capabilities(const Actuator& joint,
                                                             board::BoardType board_type,
                                                             const board::Channel& channel) {
  const auto& name = joint.actuator_name();
  if (!joint.has_sts3215_config())
    return absl::InvalidArgumentError("Joint " + name + " requires sts3215_config");
  if (channel.drive_config_case() != board::Channel::DRIVE_CONFIG_NOT_SET &&
      !channel.has_servo_bus())
    return absl::InvalidArgumentError("Incompatible servo-bus channel settings for joint " + name);
  ABSL_RETURN_IF_ERROR(ValidateIdlePosition(joint));
  const auto& sts = joint.sts3215_config();
  if (!MatchesServo(sts, channel))
    return absl::InvalidArgumentError("Mismatched servo_id for joint " + name);
  if (!HasValidMoveSpeed(sts) ||
      (sts.hold_position_on_enable() && board_type != board::FEETECH_BUS))
    return absl::InvalidArgumentError("Invalid STS3215 speed or hold policy for joint " + name);
  const double lower = joint.operational_lower_limit();
  const double upper = joint.operational_upper_limit();
  if (!HasSingleTurnLimits(joint) || lower != std::trunc(lower) || upper != std::trunc(upper))
    return absl::InvalidArgumentError(
        "Joint " + name + " requires ordered integer operational limits in [0, 4095] ticks");
  const double physical_lower = joint.physical_lower_limit();
  const double physical_upper = joint.physical_upper_limit();
  if ((physical_lower || physical_upper) &&
      !(IsSts3215SingleTurnPosition(physical_lower) && physical_lower <= lower &&
        upper <= physical_upper && IsSts3215SingleTurnPosition(physical_upper)))
    return absl::InvalidArgumentError("Inconsistent physical limits for joint " + name);
  return JointCapabilities{::config::KinematicLink::REVOLUTE,
                           JointInterface::kPositionRadians,
                           JointInterface::kPositionRadians,
                           {kSts3215Ticks.ToRadians(lower), kSts3215Ticks.ToRadians(upper)}};
}

absl::Status ValidateSts3215Action(const SingleAction& action,
                                   const google::protobuf::RepeatedPtrField<board::Board>& boards) {
  const auto& actuator = action.actuator();
  if (actuator.motor_type() == MOTOR_STS3215) ABSL_RETURN_IF_ERROR(ValidateIdlePosition(actuator));
  const auto& sts = actuator.sts3215_config();
  if (!sts.hold_position_on_enable()) return absl::OkStatus();
  ABSL_ASSIGN_OR_RETURN(
      auto binding,
      board::ResolveChannelConfig(
          boards, actuator.actuator_name(), actuator.board_name(), actuator.channel()));
  if (action.action_type() != ACTUATOR || actuator.motor_type() != MOTOR_STS3215 ||
      binding.board->board_type() != board::FEETECH_BUS ||
      binding.channel->drive() != board::SERVO_BUS_UART || !binding.channel->has_servo_bus() ||
      !MatchesServo(sts, *binding.channel))
    return absl::InvalidArgumentError("Position hold requires a matching Feetech STS3215 channel");
  if (!HasSingleTurnLimits(actuator) || !HasValidMoveSpeed(sts))
    return absl::InvalidArgumentError(
        "STS3215 position hold requires single-turn limits and positive speed");
  return absl::OkStatus();
}

}  // namespace robot::action::internal
