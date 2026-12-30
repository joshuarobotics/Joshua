#pragma once

#include <map>
#include <string>

#include "absl/status/statusor.h"
#include "config/proto/config.pb.h"

namespace ros2_control_adapter {

struct ControlDescription {
  std::string urdf;
  std::string controllers_yaml;
};

absl::StatusOr<ControlDescription> MapJointControl(
    const config::Config& config,
    const std::string& urdf,
    const std::map<std::string, std::string>& vendor_plugins = {});

}  // namespace ros2_control_adapter
