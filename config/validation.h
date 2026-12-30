#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "config/proto/config.pb.h"
#include "config/proto/physical_layout.pb.h"
#include "robot/action/motors/motor_capabilities.h"
#include "robot/action/proto/action.pb.h"
#include "robot/board/proto/board.pb.h"
#include "robot/comm/proto/comm.pb.h"

namespace config {

// Config-wide entry point for integrity checks before launching nodes. Composes
// resource, node-assignment, serial-setting, and bus-ownership checks; additional
// config sections can add their checks here. Does not open hardware or create
// drivers. Sensor config checks and dependency extraction are private to this
// module; factories retain defensive checks at construction boundaries.
absl::Status ValidateConfig(const config::Config& config);

using robot::action::JointCapabilities;
using robot::action::JointInterface;
using robot::action::JointPositionLimits;

enum class ControlBoardOwner { kJoshua, kVendor };

struct ResolvedControlBoard {
  robot::board::BoardType type;
  robot::comm::Comm comm;
  ControlBoardOwner owner;
};

struct ResolvedControlJoint {
  robot::action::Actuator actuator;
  robot::board::Channel channel;
  JointCapabilities capabilities;
};

struct ResolvedJointMapping {
  uint32_t update_rate_hz = 0;
  std::map<std::string, ResolvedControlBoard> boards;
  std::vector<ResolvedControlJoint> joints;
  std::map<uint64_t, std::size_t> joint_index_by_id;
};

const std::string& ModelJointName(const robot::action::Actuator& actuator);

absl::StatusOr<ResolvedJointMapping> ValidateAndResolveJointMapping(const Config& config,
                                                                    const PhysicalLayout& model);

using JointLimitsByName = std::map<std::string, JointPositionLimits>;

absl::StatusOr<JointLimitsByName> ValidateAndResolveJointLimits(const Config& config,
                                                                const PhysicalLayout& model);

// Shared by preset validation and runtime checks of the inherited domain.
absl::Status ValidateRos2Network(const Ros2NetworkConfig& config);

inline uint32_t ParticipantScanCount(const Ros2NetworkConfig& config) {
  return config.has_participant_scan_count() ? config.participant_scan_count() : 32;
}

}  // namespace config
