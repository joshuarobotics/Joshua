#pragma once

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "config/proto/physical_layout.pb.h"
#include "google/protobuf/repeated_ptr_field.h"
#include "robot/action/proto/action.pb.h"
#include "robot/board/proto/board.pb.h"

namespace robot::action {

struct JointPositionLimits {
  double lower_rad;
  double upper_rad;
};

enum class JointInterface { kPositionRadians };

struct JointCapabilities {
  ::config::KinematicLink::JointType joint_type;
  JointInterface command;
  JointInterface state;
  JointPositionLimits position_limits;
  bool can_enable_at_present_position = false;
};

absl::StatusOr<JointCapabilities> ResolveMotorCapabilities(const Actuator& joint,
                                                           board::BoardType board_type,
                                                           const board::Channel& channel);

absl::Status ValidateSingleActionMotor(
    const SingleAction& action, const google::protobuf::RepeatedPtrField<board::Board>& boards);

}  // namespace robot::action
