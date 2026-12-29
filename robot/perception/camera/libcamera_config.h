#pragma once

#include "absl/status/status.h"
#include "robot/perception/proto/perception.pb.h"

namespace robot::perception {

inline absl::Status ValidateLibcameraConfig(const LibcameraConfig& config) {
  if (!config.width() || !config.height()) {
    return absl::InvalidArgumentError("libcamera_config width and height must be positive.");
  }
  if (!config.fps() || config.fps() > 1000) {
    return absl::InvalidArgumentError("libcamera_config.fps must be 1..1000.");
  }
  if (config.buffer_count() != 0 && (config.buffer_count() < 2 || config.buffer_count() > 16)) {
    return absl::InvalidArgumentError("libcamera_config.buffer_count must be 0 or 2..16.");
  }
  return absl::OkStatus();
}

}  // namespace robot::perception
