#include "robot/action/motors/motor_capabilities.h"

#include "robot/action/motors/sts3215_capabilities.h"
#include "robot/board/factory/motor_channel_validation.h"
#include "utils/status_macros.h"

namespace robot::action {

absl::StatusOr<JointCapabilities> ResolveMotorCapabilities(const Actuator& joint,
                                                           board::BoardType board_type,
                                                           const board::Channel& channel) {
  ABSL_RETURN_IF_ERROR(board::ValidateMotorChannel(joint.motor_type(), channel.drive()));
  switch (joint.motor_type()) {
    case MOTOR_STS3215:
      return internal::ResolveSts3215Capabilities(joint, board_type, channel);
    default:
      return absl::InvalidArgumentError("Unsupported joint control motor for " +
                                        joint.actuator_name());
  }
}

absl::Status ValidateSingleActionMotor(
    const SingleAction& action, const google::protobuf::RepeatedPtrField<board::Board>& boards) {
  switch (action.actuator().action_config_case()) {
    case Actuator::kSts3215Config:
      return internal::ValidateSts3215Action(action, boards);
    default:
      return absl::OkStatus();
  }
}

}  // namespace robot::action
