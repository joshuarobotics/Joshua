#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "robot/perception/camera/libcamera_config.h"
#include "robot/perception/interfaces/camera_interface.h"
#include "robot/perception/proto/perception.pb.h"
#include "robot/perception/proto/perception_packet.pb.h"
#include "utils/robot_time.h"

namespace robot::perception {

int64_t ComputeFrameDurationUs(uint32_t fps);
absl::Status PackBgr8Frame(const uint8_t* src,
                           size_t src_size,
                           uint32_t width,
                           uint32_t height,
                           uint32_t stride,
                           std::string* out);

struct LibcameraFrameMetadata {
  enum class Status {
    kSuccess,
    kCancelled,
    kError,
    kStartup,
  };
  Status status = Status::kSuccess;
  size_t plane_count = 0;
  size_t bytes_used = 0;
};

struct LibcameraCompletedRequest {
  virtual ~LibcameraCompletedRequest() = default;
  virtual bool RequestComplete() const = 0;
  virtual bool HasBuffer() const = 0;
  virtual LibcameraFrameMetadata ReadMetadata() const = 0;
  virtual int DmaFd() const = 0;
  virtual const uint8_t* Data() const = 0;
  virtual size_t DataLength() const = 0;
};

struct LibcameraStreamInfo {
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t stride = 0;
};

class LibcameraBackend {
 public:
  using FrameCallback = std::function<void(LibcameraCompletedRequest*)>;
  virtual ~LibcameraBackend() = default;
  virtual absl::StatusOr<LibcameraStreamInfo> Start(const LibcameraConfig& config,
                                                    const std::string& id,
                                                    FrameCallback on_complete) = 0;
  virtual absl::Status Requeue(LibcameraCompletedRequest* request) = 0;
  virtual absl::Status SyncBuffer(int fd, uint64_t flags) = 0;
  virtual absl::Status Stop() = 0;
};

class LibcameraCamera : public CameraInterface {
 public:
  static constexpr auto kDefaultFrameTimeout = std::chrono::milliseconds(2000);
  static constexpr auto kDefaultStopPollInterval = std::chrono::milliseconds(50);

  explicit LibcameraCamera(const SinglePerception& camera_config);
  LibcameraCamera(const SinglePerception& camera_config,
                  std::unique_ptr<LibcameraBackend> backend,
                  std::chrono::milliseconds frame_timeout = kDefaultFrameTimeout,
                  std::chrono::milliseconds stop_poll_interval = kDefaultStopPollInterval,
                  std::function<absl::StatusOr<double>()> robot_time = joshua::TryRobotTime,
                  std::function<std::chrono::steady_clock::time_point()> steady_now =
                      std::chrono::steady_clock::now);
  ~LibcameraCamera() override;

  absl::Status Init() override;
  std::string GetId() override;
  absl::StatusOr<PerceptionPacket> GetData() override;
  void RequestStop() noexcept override {
    stopping_.store(true);
  }
  absl::Status Teardown() override;

 private:
  struct PendingFrame {
    LibcameraCompletedRequest* request = nullptr;
    std::chrono::steady_clock::time_point receipt_steady{};
    absl::StatusOr<double> robot_time = 0.0;
  };

  void OnRequestComplete(LibcameraCompletedRequest* request);
  absl::Status TeardownLocked();

  std::string id_;
  LibcameraConfig config_;
  std::unique_ptr<LibcameraBackend> backend_;
  std::chrono::milliseconds frame_timeout_;
  std::chrono::milliseconds stop_poll_interval_;
  std::function<absl::StatusOr<double>()> robot_time_;
  std::function<std::chrono::steady_clock::time_point()> steady_now_;
  std::atomic<bool> stopping_{false};
  std::atomic<bool> tearing_down_{false};

  std::mutex lifecycle_mutex_;
  std::mutex frame_mutex_;
  std::condition_variable frame_cv_;
  PendingFrame pending_request_{};

  uint32_t negotiated_width_ = 0;
  uint32_t negotiated_height_ = 0;
  uint32_t negotiated_stride_ = 0;
  uint32_t consecutive_frame_errors_ = 0;
  bool started_ = false;
  PerceptionPacket reusable_packet_;
};

}  // namespace robot::perception
