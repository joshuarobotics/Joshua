#pragma once

#include <map>
#include <string>
#include <vector>

#include "absl/status/statusor.h"
#include "config/proto/config.pb.h"
#include "config/validation.h"
#include "hardware_interface/hardware_info.hpp"

namespace ros2_control_adapter {

struct ControlDescription {
  std::string urdf;
  std::string controllers_yaml;
};

absl::StatusOr<ControlDescription> MapJointControl(
    const config::Config& config,
    const std::string& urdf,
    const std::map<std::string, std::string>& vendor_plugins = {});

absl::StatusOr<std::vector<config::ResolvedControlJoint>> ResolveBoardJoints(
    const config::Config& config, const hardware_interface::HardwareInfo& info);

}  // namespace ros2_control_adapter
