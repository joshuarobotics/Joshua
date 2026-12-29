#include "robot/perception/camera/libcamera_camera.h"

#include <glog/logging.h>
#include <libcamera/libcamera.h>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <limits>
#include <map>
#include <type_traits>
#include <utility>
#include <vector>

#include "absl/strings/str_cat.h"

namespace robot::perception {
namespace {

constexpr uint32_t kDefaultBufferCount = 4;
constexpr uint32_t kMaxConsecutiveFrameErrors = 8;

template <typename T, typename = void>
struct HasFrameStartup : std::false_type {};

template <typename T>
struct HasFrameStartup<T, std::void_t<decltype(T::FrameStartup)>> : std::true_type {};

template <typename Metadata>
bool IsStartupFrame(typename Metadata::Status status) {
  if constexpr (HasFrameStartup<Metadata>::value) {
    return status == Metadata::FrameStartup;
  } else {
    static_cast<void>(status);
    return false;
  }
}

LibcameraFrameMetadata::Status ConvertFrameStatus(libcamera::FrameMetadata::Status status) {
  if (IsStartupFrame<libcamera::FrameMetadata>(status)) {
    return LibcameraFrameMetadata::Status::kStartup;
  }
  switch (status) {
    case libcamera::FrameMetadata::FrameSuccess:
      return LibcameraFrameMetadata::Status::kSuccess;
    case libcamera::FrameMetadata::FrameCancelled:
      return LibcameraFrameMetadata::Status::kCancelled;
    case libcamera::FrameMetadata::FrameError:
    default:
      return LibcameraFrameMetadata::Status::kError;
  }
}

struct MappedBuffer {
  int fd = -1;
  void* base = nullptr;
  size_t map_length = 0;
  const uint8_t* data = nullptr;
  size_t data_length = 0;
};

class RealLibcameraRequest final : public LibcameraCompletedRequest {
 public:
  RealLibcameraRequest(libcamera::Request* request,
                       libcamera::Stream* stream,
                       const std::map<const libcamera::FrameBuffer*, MappedBuffer>* mapped_buffers)
      : request_(request), stream_(stream), mapped_buffers_(mapped_buffers) {}

  libcamera::Request* raw_request() const {
    return request_;
  }

  bool RequestComplete() const override {
    return request_ && request_->status() == libcamera::Request::RequestComplete;
  }

  bool HasBuffer() const override {
    return FindBuffer() != nullptr;
  }

  LibcameraFrameMetadata ReadMetadata() const override {
    LibcameraFrameMetadata out;
    const libcamera::FrameBuffer* buffer = FindBuffer();
    if (!buffer) return out;
    const auto& metadata = buffer->metadata();
    out.status = ConvertFrameStatus(metadata.status);
    out.plane_count = metadata.planes().size();
    if (!metadata.planes().empty()) {
      out.bytes_used = static_cast<size_t>(metadata.planes()[0].bytesused);
    }
    return out;
  }

  int DmaFd() const override {
    const MappedBuffer* mapped = FindMapping();
    return mapped ? mapped->fd : -1;
  }

  const uint8_t* Data() const override {
    const MappedBuffer* mapped = FindMapping();
    return mapped ? mapped->data : nullptr;
  }

  size_t DataLength() const override {
    const MappedBuffer* mapped = FindMapping();
    return mapped ? mapped->data_length : 0;
  }

 private:
  const libcamera::FrameBuffer* FindBuffer() const {
    if (!request_) return nullptr;
    const auto it = request_->buffers().find(stream_);
    if (it == request_->buffers().end()) return nullptr;
    return it->second;
  }

  const MappedBuffer* FindMapping() const {
    const libcamera::FrameBuffer* buffer = FindBuffer();
    if (!buffer || !mapped_buffers_) return nullptr;
    const auto it = mapped_buffers_->find(buffer);
    if (it == mapped_buffers_->end()) return nullptr;
    return &it->second;
  }

  libcamera::Request* request_;
  libcamera::Stream* stream_;
  const std::map<const libcamera::FrameBuffer*, MappedBuffer>* mapped_buffers_;
};

class RealLibcameraBackend final : public LibcameraBackend {
 public:
  ~RealLibcameraBackend() override {
    (void)Stop();
  }

  absl::StatusOr<LibcameraStreamInfo> Start(const LibcameraConfig& config,
                                            const std::string& id,
                                            FrameCallback on_complete) override {
    id_ = id;
    on_complete_ = std::move(on_complete);

    auto fail = [&](absl::Status status) -> absl::StatusOr<LibcameraStreamInfo> {
      (void)Stop();
      return status;
    };

    camera_manager_ = std::make_unique<libcamera::CameraManager>();
    if (int rc = camera_manager_->start(); rc != 0) {
      return fail(absl::InternalError(
          absl::StrCat("Failed to start libcamera CameraManager for ", id_, ": ", rc)));
    }

    absl::Status select_error;
    {
      const auto cameras = camera_manager_->cameras();
      if (cameras.empty()) {
        select_error =
            absl::UnavailableError(absl::StrCat("No libcamera cameras available for ", id_));
      } else if (!config.camera_id().empty()) {
        std::string available_ids;
        for (const auto& cam : cameras) {
          if (!available_ids.empty()) available_ids += ", ";
          available_ids += cam->id();
          if (cam->id() == config.camera_id()) {
            camera_ = cam;
            break;
          }
        }
        if (!camera_) {
          select_error =
              absl::UnavailableError(absl::StrCat("Configured libcamera camera_id not found for ",
                                                  id_,
                                                  ": ",
                                                  config.camera_id(),
                                                  " (available: ",
                                                  available_ids,
                                                  ")"));
        }
      } else if (config.index() < cameras.size()) {
        camera_ = cameras[config.index()];
      } else {
        select_error = absl::UnavailableError(
            absl::StrCat("libcamera index ", config.index(), " out of range for ", id_));
      }
    }
    if (!select_error.ok()) {
      return fail(select_error);
    }

    if (int rc = camera_->acquire(); rc != 0) {
      return fail(absl::UnavailableError(
          absl::StrCat("Failed to acquire libcamera device ", camera_->id(), ": ", rc)));
    }
    camera_acquired_ = true;

    auto cam_config = camera_->generateConfiguration({libcamera::StreamRole::VideoRecording});
    if (!cam_config || cam_config->empty()) {
      return fail(absl::InternalError(
          absl::StrCat("Failed to generate libcamera configuration for ", id_)));
    }

    auto& stream_cfg = cam_config->at(0);
    // libcamera formats::RGB888 (DRM RG24) is stored as [B, G, R] bytes in memory.
    stream_cfg.pixelFormat = libcamera::formats::RGB888;
    stream_cfg.size.width = config.width();
    stream_cfg.size.height = config.height();
    stream_cfg.bufferCount = config.buffer_count() ? config.buffer_count() : kDefaultBufferCount;

    const auto validation = cam_config->validate();
    if (validation == libcamera::CameraConfiguration::Invalid) {
      return fail(absl::InvalidArgumentError(
          absl::StrCat("Invalid libcamera stream configuration for ", id_)));
    }
    if (stream_cfg.pixelFormat != libcamera::formats::RGB888) {
      return fail(absl::FailedPreconditionError(absl::StrCat("libcamera device ",
                                                             camera_->id(),
                                                             " did not negotiate RGB888 (got ",
                                                             stream_cfg.pixelFormat.toString(),
                                                             ")")));
    }

    if (int rc = camera_->configure(cam_config.get()); rc != 0) {
      return fail(absl::InternalError(
          absl::StrCat("Failed to configure libcamera device ", camera_->id(), ": ", rc)));
    }

    stream_ = stream_cfg.stream();
    LibcameraStreamInfo info{stream_cfg.size.width, stream_cfg.size.height, stream_cfg.stride};

    allocator_ = std::make_unique<libcamera::FrameBufferAllocator>(camera_);
    if (int rc = allocator_->allocate(stream_); rc < 0) {
      return fail(absl::InternalError(
          absl::StrCat("Failed to allocate libcamera buffers for ", id_, ": ", rc)));
    }

    const auto& buffers = allocator_->buffers(stream_);
    if (buffers.empty()) {
      return fail(absl::InternalError(absl::StrCat("libcamera allocated zero buffers for ", id_)));
    }

    for (const auto& buffer : buffers) {
      if (buffer->planes().size() != 1) {
        return fail(absl::FailedPreconditionError(
            absl::StrCat("Expected single-planar RGB888 buffer for ", id_)));
      }
      const auto& plane = buffer->planes()[0];
      const int fd = plane.fd.get();
      if (fd < 0) {
        return fail(absl::InternalError(
            absl::StrCat("Invalid DMA buffer descriptor for libcamera device ", id_)));
      }
      const size_t map_length =
          static_cast<size_t>(plane.offset) + static_cast<size_t>(plane.length);
      void* base = mmap(nullptr, map_length, PROT_READ, MAP_SHARED, fd, 0);
      if (base == MAP_FAILED) {
        return fail(absl::InternalError(absl::StrCat("mmap failed for libcamera buffer on ", id_)));
      }
      mapped_buffers_[buffer.get()] = MappedBuffer{
          fd,
          base,
          map_length,
          static_cast<const uint8_t*>(base) + plane.offset,
          plane.length,
      };

      auto request = camera_->createRequest();
      if (!request) {
        return fail(
            absl::InternalError(absl::StrCat("Failed to create libcamera request for ", id_)));
      }
      if (int rc = request->addBuffer(stream_, buffer.get()); rc < 0) {
        return fail(absl::InternalError(
            absl::StrCat("Failed to attach libcamera buffer to request for ", id_, ": ", rc)));
      }
      auto* raw_request = request.get();
      real_requests_[raw_request] =
          std::make_unique<RealLibcameraRequest>(raw_request, stream_, &mapped_buffers_);
      requests_.push_back(std::move(request));
    }

    camera_->requestCompleted.connect(this, &RealLibcameraBackend::HandleRequestCompleted);
    signal_connected_ = true;

    libcamera::ControlList controls(camera_->controls());
    const int64_t frame_duration_us = ComputeFrameDurationUs(config.fps());
    const std::array<int64_t, 2> limits = {frame_duration_us, frame_duration_us};
    controls.set(libcamera::controls::FrameDurationLimits,
                 libcamera::Span<const int64_t, 2>(limits));

    if (int rc = camera_->start(&controls); rc != 0) {
      return fail(absl::InternalError(
          absl::StrCat("Failed to start libcamera device ", camera_->id(), ": ", rc)));
    }
    started_ = true;

    for (auto& request : requests_) {
      if (int rc = camera_->queueRequest(request.get()); rc < 0) {
        return fail(absl::InternalError(
            absl::StrCat("Failed to queue libcamera request for ", id_, ": ", rc)));
      }
    }

    LOG(INFO) << "libcamera initialized for " << id_ << " (" << camera_->id() << "): " << info.width
              << "x" << info.height << " stride=" << info.stride
              << " requested_fps=" << config.fps() << " buffers=" << buffers.size();
    return info;
  }

  absl::Status Requeue(LibcameraCompletedRequest* request) override {
    if (!request || !camera_) return absl::OkStatus();
    auto* raw = static_cast<RealLibcameraRequest*>(request)->raw_request();
    raw->reuse(libcamera::Request::ReuseBuffers);
    if (int rc = camera_->queueRequest(raw); rc < 0) {
      return absl::InternalError(
          absl::StrCat("Failed to requeue libcamera request for ", id_, ": ", rc));
    }
    return absl::OkStatus();
  }

  absl::Status SyncBuffer(int fd, uint64_t flags) override {
    if (fd < 0) {
      return absl::InternalError(
          absl::StrCat("Invalid DMA buffer descriptor for libcamera sync on ", id_));
    }
    struct dma_buf_sync sync {};
    sync.flags = flags;
    while (ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync) == -1) {
      if (errno == EINTR) continue;
      return absl::InternalError(absl::StrCat("DMA_BUF_IOCTL_SYNC failed for ",
                                              id_,
                                              " (flags=",
                                              flags,
                                              ", errno=",
                                              errno,
                                              ": ",
                                              std::strerror(errno),
                                              ")"));
    }
    return absl::OkStatus();
  }

  absl::Status Stop() override {
    int stop_rc = 0;
    if (camera_ && started_) {
      stop_rc = camera_->stop();
      started_ = false;
    }
    if (camera_ && signal_connected_) {
      camera_->requestCompleted.disconnect(this, &RealLibcameraBackend::HandleRequestCompleted);
      signal_connected_ = false;
    }
    real_requests_.clear();
    requests_.clear();
    ClearMappings();
    allocator_.reset();
    stream_ = nullptr;
    if (camera_ && camera_acquired_) {
      camera_->release();
      camera_acquired_ = false;
    }
    camera_.reset();
    if (camera_manager_) {
      camera_manager_->stop();
      camera_manager_.reset();
    }
    on_complete_ = {};
    if (stop_rc != 0) {
      return absl::InternalError(
          absl::StrCat("Failed to stop libcamera device for ", id_, ": ", stop_rc));
    }
    return absl::OkStatus();
  }

 private:
  void HandleRequestCompleted(libcamera::Request* request) {
    if (!on_complete_) return;
    const auto it = real_requests_.find(request);
    if (it == real_requests_.end()) return;
    on_complete_(it->second.get());
  }

  void ClearMappings() {
    for (auto& [buffer, mapping] : mapped_buffers_) {
      (void)buffer;
      if (mapping.base && mapping.base != MAP_FAILED && mapping.map_length > 0) {
        munmap(mapping.base, mapping.map_length);
      }
    }
    mapped_buffers_.clear();
  }

  std::string id_;
  FrameCallback on_complete_;
  std::unique_ptr<libcamera::CameraManager> camera_manager_;
  std::shared_ptr<libcamera::Camera> camera_;
  libcamera::Stream* stream_ = nullptr;
  std::unique_ptr<libcamera::FrameBufferAllocator> allocator_;
  std::vector<std::unique_ptr<libcamera::Request>> requests_;
  std::map<libcamera::Request*, std::unique_ptr<RealLibcameraRequest>> real_requests_;
  std::map<const libcamera::FrameBuffer*, MappedBuffer> mapped_buffers_;
  bool started_ = false;
  bool signal_connected_ = false;
  bool camera_acquired_ = false;
};

}  // namespace

int64_t ComputeFrameDurationUs(uint32_t fps) {
  return 1'000'000LL / static_cast<int64_t>(fps);
}

absl::Status PackBgr8Frame(const uint8_t* src,
                           size_t src_size,
                           uint32_t width,
                           uint32_t height,
                           uint32_t stride,
                           std::string* out) {
  if (!src || !out) {
    return absl::InvalidArgumentError("Null frame buffer pointer.");
  }
  if (!width || !height) {
    return absl::InvalidArgumentError("Frame dimensions must be positive.");
  }
  constexpr uint64_t kBytesPerPixel = 3;
  const uint64_t row_bytes = static_cast<uint64_t>(width) * kBytesPerPixel;
  if (row_bytes > std::numeric_limits<size_t>::max() || stride < row_bytes) {
    return absl::InvalidArgumentError("Frame stride is smaller than row width.");
  }
  const uint64_t min_src_size =
      row_bytes + static_cast<uint64_t>(height - 1) * static_cast<uint64_t>(stride);
  if (src_size < min_src_size) {
    return absl::InternalError("Captured frame buffer is smaller than negotiated dimensions.");
  }
  const uint64_t total_bytes = row_bytes * static_cast<uint64_t>(height);
  if (total_bytes > std::numeric_limits<size_t>::max()) {
    return absl::InvalidArgumentError("Frame byte size overflows size_t.");
  }

  const auto packed_size = static_cast<size_t>(total_bytes);
  const auto row_size = static_cast<size_t>(row_bytes);
  if (stride == row_bytes) {
    out->assign(reinterpret_cast<const char*>(src), packed_size);
    return absl::OkStatus();
  }
  out->resize(packed_size);
  char* dst = out->data();
  for (uint32_t y = 0; y < height; ++y) {
    std::memcpy(dst + static_cast<size_t>(y) * row_size,
                src + static_cast<size_t>(y) * static_cast<size_t>(stride),
                row_size);
  }
  return absl::OkStatus();
}

LibcameraCamera::LibcameraCamera(const SinglePerception& camera_config)
    : LibcameraCamera(camera_config, std::make_unique<RealLibcameraBackend>()) {}

LibcameraCamera::LibcameraCamera(const SinglePerception& camera_config,
                                 std::unique_ptr<LibcameraBackend> backend,
                                 std::chrono::milliseconds frame_timeout,
                                 std::chrono::milliseconds stop_poll_interval,
                                 std::function<absl::StatusOr<double>()> robot_time,
                                 std::function<std::chrono::steady_clock::time_point()> steady_now)
    : id_(camera_config.sensor_name()),
      config_(camera_config.libcamera_config()),
      backend_(std::move(backend)),
      frame_timeout_(frame_timeout),
      stop_poll_interval_(stop_poll_interval),
      robot_time_(std::move(robot_time)),
      steady_now_(std::move(steady_now)) {}

LibcameraCamera::~LibcameraCamera() {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  const absl::Status status = TeardownLocked();
  if (!status.ok()) {
    LOG(ERROR) << "LibcameraCamera teardown failed in destructor for " << id_ << ": " << status;
  }
}

std::string LibcameraCamera::GetId() {
  return id_;
}

absl::Status LibcameraCamera::Init() {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  if (stopping_.load()) return absl::CancelledError("Camera stopped");
  const absl::Status config_status = ValidateLibcameraConfig(config_);
  if (!config_status.ok()) return config_status;
  if (!backend_) {
    return absl::FailedPreconditionError("libcamera backend is not configured.");
  }

  if (started_) return absl::OkStatus();
  tearing_down_.store(false);

  const absl::StatusOr<LibcameraStreamInfo> info = backend_->Start(
      config_, id_, [this](LibcameraCompletedRequest* request) { OnRequestComplete(request); });
  if (!info.ok()) {
    (void)TeardownLocked();
    return info.status();
  }
  negotiated_width_ = info->width;
  negotiated_height_ = info->height;
  negotiated_stride_ = info->stride;
  started_ = true;
  return absl::OkStatus();
}

void LibcameraCamera::OnRequestComplete(LibcameraCompletedRequest* request) {
  if (!request || stopping_.load() || tearing_down_.load() || !request->RequestComplete()) {
    return;
  }
  const bool has_buffer = request->HasBuffer();
  LibcameraFrameMetadata metadata;
  if (has_buffer) {
    metadata = request->ReadMetadata();
    const bool is_startup = metadata.status == LibcameraFrameMetadata::Status::kStartup;
    if (is_startup || metadata.status == LibcameraFrameMetadata::Status::kError) {
      bool allow_retry = is_startup;
      if (metadata.status == LibcameraFrameMetadata::Status::kError) {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        if (consecutive_frame_errors_ < kMaxConsecutiveFrameErrors) {
          ++consecutive_frame_errors_;
          allow_retry = true;
        }
      }
      if (allow_retry) {
        if (!stopping_.load() && !tearing_down_.load()) {
          const absl::Status requeue_status = backend_->Requeue(request);
          if (!requeue_status.ok()) {
            LOG(WARNING) << "Failed to requeue dropped libcamera request for " << id_ << ": "
                         << requeue_status;
          }
        }
        return;
      }
    }
  }

  const auto receipt_steady = steady_now_();
  const absl::StatusOr<double> receipt_robot_time = robot_time_();

  LibcameraCompletedRequest* superseded = nullptr;
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    if (stopping_.load() || tearing_down_.load()) return;
    if (has_buffer && metadata.status == LibcameraFrameMetadata::Status::kSuccess) {
      consecutive_frame_errors_ = 0;
    }
    superseded = pending_request_.request;
    pending_request_ = PendingFrame{request, receipt_steady, receipt_robot_time};
  }
  frame_cv_.notify_one();
  if (superseded && !stopping_.load() && !tearing_down_.load()) {
    const absl::Status requeue_status = backend_->Requeue(superseded);
    if (!requeue_status.ok()) {
      LOG(WARNING) << "Failed to requeue superseded libcamera request for " << id_ << ": "
                   << requeue_status;
    }
  }
}

absl::StatusOr<PerceptionPacket> LibcameraCamera::GetData() {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  if (stopping_.load()) return absl::CancelledError("Camera stopped");
  if (!started_) return absl::FailedPreconditionError("Camera requires Init before read");

  const auto deadline = std::chrono::steady_clock::now() + frame_timeout_;
  PendingFrame pending;
  {
    std::unique_lock<std::mutex> frame_lock(frame_mutex_);
    while (!pending_request_.request) {
      if (stopping_.load()) return absl::CancelledError("Camera stopped");
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return absl::DeadlineExceededError(
            absl::StrCat("Timed out waiting for libcamera frame from ", id_));
      }
      const auto wait_until = std::min(now + stop_poll_interval_, deadline);
      frame_cv_.wait_until(frame_lock, wait_until);
    }
    pending = std::move(pending_request_);
    pending_request_ = {};
  }

  auto requeue = [&]() -> absl::Status {
    if (stopping_.load() || tearing_down_.load()) return absl::OkStatus();
    return backend_->Requeue(pending.request);
  };

  if (stopping_.load()) return absl::CancelledError("Camera stopped");

  if (!pending.request->HasBuffer()) {
    (void)requeue();
    return absl::InternalError(
        absl::StrCat("Completed libcamera request missing buffer for ", id_));
  }
  const LibcameraFrameMetadata metadata = pending.request->ReadMetadata();
  if (metadata.status != LibcameraFrameMetadata::Status::kSuccess || metadata.plane_count == 0) {
    const absl::Status error =
        absl::InternalError(absl::StrCat("libcamera frame capture failed for ",
                                         id_,
                                         " (status=",
                                         static_cast<int>(metadata.status),
                                         ", planes=",
                                         metadata.plane_count,
                                         ")"));
    (void)requeue();
    return error;
  }
  if (!pending.robot_time.ok()) {
    (void)requeue();
    return pending.robot_time.status();
  }
  const uint8_t* data = pending.request->Data();
  const size_t data_length = pending.request->DataLength();
  if (!data || data_length == 0) {
    (void)requeue();
    return absl::InternalError(absl::StrCat("libcamera buffer mapping missing for ", id_));
  }

  const size_t bytes_used = std::min(metadata.bytes_used, data_length);
  const int dma_fd = pending.request->DmaFd();
  const absl::Status sync_start =
      backend_->SyncBuffer(dma_fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ);
  if (!sync_start.ok()) {
    (void)requeue();
    return sync_start;
  }

  reusable_packet_.Clear();
  reusable_packet_.set_perception_id(id_);
  reusable_packet_.set_timestamp(*pending.robot_time);
  reusable_packet_.mutable_sample_metadata()->set_host_receipt_steady_ns(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          pending.receipt_steady.time_since_epoch())
          .count());
  auto* image_data = reusable_packet_.mutable_image();
  image_data->set_width(static_cast<int32_t>(negotiated_width_));
  image_data->set_height(static_cast<int32_t>(negotiated_height_));
  image_data->set_channels(3);
  image_data->set_encoding("bgr8");

  const absl::Status pack_status = PackBgr8Frame(data,
                                                 bytes_used,
                                                 negotiated_width_,
                                                 negotiated_height_,
                                                 negotiated_stride_,
                                                 image_data->mutable_data());
  const absl::Status sync_end = backend_->SyncBuffer(dma_fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
  if (!sync_end.ok()) {
    reusable_packet_.Clear();
    return sync_end;
  }
  const absl::Status requeue_status = requeue();
  if (!pack_status.ok()) {
    reusable_packet_.Clear();
    return pack_status;
  }
  if (!requeue_status.ok()) {
    reusable_packet_.Clear();
    return requeue_status;
  }
  return reusable_packet_;
}

absl::Status LibcameraCamera::Teardown() {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  return TeardownLocked();
}

absl::Status LibcameraCamera::TeardownLocked() {
  tearing_down_.store(true);
  {
    std::lock_guard<std::mutex> frame_lock(frame_mutex_);
    pending_request_ = {};
    consecutive_frame_errors_ = 0;
  }
  const absl::Status stop_status = backend_ ? backend_->Stop() : absl::OkStatus();
  started_ = false;
  negotiated_width_ = 0;
  negotiated_height_ = 0;
  negotiated_stride_ = 0;
  return stop_status;
}

}  // namespace robot::perception
