#pragma once

#include "robot/action/motors/motor_capabilities.h"

namespace robot::action::internal {

absl::StatusOr<JointCapabilities> ResolveSts3215Capabilities(const Actuator& joint,
                                                             board::BoardType board_type,
                                                             const board::Channel& channel);

absl::Status ValidateSts3215Action(const SingleAction& action,
                                   const google::protobuf::RepeatedPtrField<board::Board>& boards);

}  // namespace robot::action::internal
