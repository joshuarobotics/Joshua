#include "robot/perception/camera/libcamera_camera.h"

#include <linux/dma-buf.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "gtest/gtest.h"

namespace robot::perception {
namespace {

using namespace std::chrono_literals;

SinglePerception MakePerception(uint32_t width = 2, uint32_t height = 2, uint32_t fps = 30) {
  SinglePerception perception;
  perception.set_sensor_name("pi_cam");
  perception.set_sensor_type(IMAGE);
  auto* cfg = perception.mutable_libcamera_config();
  cfg->set_width(width);
  cfg->set_height(height);
  cfg->set_fps(fps);
  return perception;
}

class FakeRequest final : public LibcameraCompletedRequest {
 public:
  FakeRequest(int id, int dma_fd, std::vector<uint8_t> data, LibcameraFrameMetadata metadata)
      : id_(id), dma_fd_(dma_fd), data_(std::move(data)), metadata_(metadata) {}

  int id() const {
    return id_;
  }

  bool RequestComplete() const override {
    return request_complete_;
  }

  bool HasBuffer() const override {
    return has_buffer_;
  }

  LibcameraFrameMetadata ReadMetadata() const override {
    std::lock_guard<std::mutex> lock(mutex_);
    return metadata_;
  }

  void SetMetadata(LibcameraFrameMetadata metadata) {
    std::lock_guard<std::mutex> lock(mutex_);
    metadata_ = metadata;
  }

  int DmaFd() const override {
    return dma_fd_;
  }

  const uint8_t* Data() const override {
    return data_.empty() ? nullptr : data_.data();
  }

  size_t DataLength() const override {
    return data_.size();
  }

  std::vector<uint8_t>& MutableData() {
    return data_;
  }

  bool request_complete_ = true;
  bool has_buffer_ = true;

 private:
  int id_;
  int dma_fd_;
  std::vector<uint8_t> data_;
  mutable std::mutex mutex_;
  LibcameraFrameMetadata metadata_;
};

struct SyncEvent {
  int fd = -1;
  uint64_t flags = 0;
};

class FakeLibcameraBackend final : public LibcameraBackend {
 public:
  absl::StatusOr<LibcameraStreamInfo> Start(const LibcameraConfig&,
                                            const std::string&,
                                            FrameCallback on_complete) override {
    std::lock_guard<std::mutex> lock(mutex_);
    ++start_calls_;
    if (!start_status_.ok()) return start_status_;
    on_complete_ = std::move(on_complete);
    started_ = true;
    return stream_info_;
  }

  absl::Status Requeue(LibcameraCompletedRequest* request) override {
    std::function<void(LibcameraCompletedRequest*)> hook;
    absl::Status status;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto* fake = static_cast<FakeRequest*>(request);
      requeued_ids_.push_back(fake->id());
      events_.push_back("requeue:" + std::to_string(fake->id()));
      hook = on_requeue_;
      status = requeue_status_;
    }
    if (hook) hook(request);
    return status;
  }

  absl::Status SyncBuffer(int fd, uint64_t flags) override {
    std::function<void(int, uint64_t)> hook;
    absl::Status status;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      sync_events_.push_back(SyncEvent{fd, flags});
      if (flags & DMA_BUF_SYNC_END) {
        events_.push_back("sync_end:" + std::to_string(fd));
        status = sync_end_status_;
      } else {
        events_.push_back("sync_start:" + std::to_string(fd));
        status = sync_start_status_;
      }
      hook = on_sync_;
    }
    if (hook) hook(fd, flags);
    return status;
  }

  absl::Status Stop() override {
    std::lock_guard<std::mutex> lock(mutex_);
    ++stop_calls_;
    started_ = false;
    on_complete_ = {};
    return stop_status_;
  }

  void Complete(FakeRequest* request) {
    FrameCallback cb;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cb = on_complete_;
    }
    ASSERT_TRUE(cb);
    cb(request);
  }

  void SetStartStatus(absl::Status status) {
    std::lock_guard<std::mutex> lock(mutex_);
    start_status_ = std::move(status);
  }

  void SetRequeueHook(std::function<void(LibcameraCompletedRequest*)> hook) {
    std::lock_guard<std::mutex> lock(mutex_);
    on_requeue_ = std::move(hook);
  }

  void SetSyncHook(std::function<void(int, uint64_t)> hook) {
    std::lock_guard<std::mutex> lock(mutex_);
    on_sync_ = std::move(hook);
  }

  void SetSyncStatuses(absl::Status start_status, absl::Status end_status) {
    std::lock_guard<std::mutex> lock(mutex_);
    sync_start_status_ = std::move(start_status);
    sync_end_status_ = std::move(end_status);
  }

  std::vector<int> RequeuedIds() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return requeued_ids_;
  }

  std::vector<SyncEvent> SyncEvents() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sync_events_;
  }

  std::vector<std::string> Events() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return events_;
  }

  int StartCalls() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return start_calls_;
  }

  int StopCalls() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stop_calls_;
  }

  LibcameraStreamInfo stream_info_{2, 2, 6};

 private:
  mutable std::mutex mutex_;
  FrameCallback on_complete_;
  std::function<void(LibcameraCompletedRequest*)> on_requeue_;
  std::function<void(int, uint64_t)> on_sync_;
  absl::Status start_status_;
  absl::Status requeue_status_;
  absl::Status sync_start_status_;
  absl::Status sync_end_status_;
  absl::Status stop_status_;
  std::vector<int> requeued_ids_;
  std::vector<SyncEvent> sync_events_;
  std::vector<std::string> events_;
  int start_calls_ = 0;
  int stop_calls_ = 0;
  bool started_ = false;
};

TEST(LibcameraCameraTest, ValidatesDimensionsFpsAndBufferCount) {
  LibcameraConfig cfg;
  EXPECT_EQ(ValidateLibcameraConfig(cfg).code(), absl::StatusCode::kInvalidArgument);

  cfg.set_width(640);
  EXPECT_EQ(ValidateLibcameraConfig(cfg).code(), absl::StatusCode::kInvalidArgument);

  cfg.set_height(480);
  EXPECT_EQ(ValidateLibcameraConfig(cfg).code(), absl::StatusCode::kInvalidArgument);

  cfg.set_fps(0);
  EXPECT_EQ(ValidateLibcameraConfig(cfg).code(), absl::StatusCode::kInvalidArgument);

  cfg.set_fps(1001);
  EXPECT_EQ(ValidateLibcameraConfig(cfg).code(), absl::StatusCode::kInvalidArgument);

  cfg.set_fps(30);
  EXPECT_TRUE(ValidateLibcameraConfig(cfg).ok());

  cfg.set_buffer_count(1);
  EXPECT_EQ(ValidateLibcameraConfig(cfg).code(), absl::StatusCode::kInvalidArgument);

  cfg.set_buffer_count(17);
  EXPECT_EQ(ValidateLibcameraConfig(cfg).code(), absl::StatusCode::kInvalidArgument);

  cfg.set_buffer_count(2);
  EXPECT_TRUE(ValidateLibcameraConfig(cfg).ok());

  cfg.set_buffer_count(16);
  EXPECT_TRUE(ValidateLibcameraConfig(cfg).ok());
}

TEST(LibcameraCameraTest, ComputesFrameDurationInMicroseconds) {
  EXPECT_EQ(ComputeFrameDurationUs(30), 33333);
  EXPECT_EQ(ComputeFrameDurationUs(25), 40000);
  EXPECT_EQ(ComputeFrameDurationUs(1), 1000000);
}

TEST(LibcameraCameraTest, PacksContiguousFrameWithoutStridePadding) {
  const std::vector<uint8_t> src = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
  std::string out;
  ASSERT_TRUE(PackBgr8Frame(src.data(), src.size(), 2, 2, 6, &out).ok());
  EXPECT_EQ(out.size(), src.size());
  EXPECT_EQ(std::vector<uint8_t>(out.begin(), out.end()), src);
}

TEST(LibcameraCameraTest, PacksStridedRowsAndDropsPadding) {
  const std::vector<uint8_t> src = {1, 2, 3, 4, 5, 6, 0xAA, 0xBB, 7, 8, 9, 10, 11, 12, 0xCC, 0xDD};
  const std::vector<uint8_t> expected = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
  std::string out;
  ASSERT_TRUE(PackBgr8Frame(src.data(), src.size(), 2, 2, 8, &out).ok());
  EXPECT_EQ(std::vector<uint8_t>(out.begin(), out.end()), expected);
}

TEST(LibcameraCameraTest, RejectsInvalidStrideAndShortBuffers) {
  const std::vector<uint8_t> src(16, 0);
  std::string out;
  EXPECT_EQ(PackBgr8Frame(nullptr, 16, 2, 2, 6, &out).code(), absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(PackBgr8Frame(src.data(), 16, 2, 2, 6, nullptr).code(),
            absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(PackBgr8Frame(src.data(), 16, 2, 2, 5, &out).code(),
            absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(PackBgr8Frame(src.data(), 11, 2, 2, 6, &out).code(), absl::StatusCode::kInternal);
  EXPECT_EQ(PackBgr8Frame(src.data(), 13, 2, 2, 8, &out).code(), absl::StatusCode::kInternal);
}

TEST(LibcameraCameraTest, RejectsReadBeforeInitAndStopIsIdempotent) {
  SinglePerception perception = MakePerception(640, 480, 30);
  LibcameraCamera camera(perception);
  EXPECT_EQ(camera.GetId(), "pi_cam");
  EXPECT_EQ(camera.GetData().status().code(), absl::StatusCode::kFailedPrecondition);
  EXPECT_TRUE(camera.Teardown().ok());
  EXPECT_TRUE(camera.Teardown().ok());

  camera.RequestStop();
  EXPECT_EQ(camera.Init().code(), absl::StatusCode::kCancelled);
  EXPECT_EQ(camera.GetData().status().code(), absl::StatusCode::kCancelled);
}

TEST(LibcameraCameraTest, RequestStopCancelsPendingRead) {
  auto backend = std::make_unique<FakeLibcameraBackend>();
  LibcameraCamera camera(MakePerception(), std::move(backend), 2000ms, 5ms);
  ASSERT_TRUE(camera.Init().ok());

  absl::StatusOr<PerceptionPacket> result;
  const auto start = std::chrono::steady_clock::now();
  std::thread reader([&] { result = camera.GetData(); });
  std::this_thread::sleep_for(20ms);
  camera.RequestStop();
  reader.join();
  const auto elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_EQ(result.status().code(), absl::StatusCode::kCancelled);
  EXPECT_LT(elapsed, 500ms);
  EXPECT_TRUE(camera.Teardown().ok());
}

TEST(LibcameraCameraTest, TimesOutWithoutFrame) {
  auto backend = std::make_unique<FakeLibcameraBackend>();
  LibcameraCamera camera(MakePerception(), std::move(backend), 30ms, 5ms);
  ASSERT_TRUE(camera.Init().ok());

  const auto result = camera.GetData();
  EXPECT_EQ(result.status().code(), absl::StatusCode::kDeadlineExceeded);
  EXPECT_TRUE(camera.Teardown().ok());
}

TEST(LibcameraCameraTest, ReplacesAndRequeuesSupersededFrame) {
  auto backend = std::make_unique<FakeLibcameraBackend>();
  auto* backend_ptr = backend.get();
  LibcameraCamera camera(MakePerception(), std::move(backend), 100ms, 5ms, [] { return 12.5; });
  ASSERT_TRUE(camera.Init().ok());

  FakeRequest first(
      1, 10, std::vector<uint8_t>(12, 0x11), {LibcameraFrameMetadata::Status::kSuccess, 1, 12});
  FakeRequest second(
      2, 11, std::vector<uint8_t>(12, 0x22), {LibcameraFrameMetadata::Status::kSuccess, 1, 12});
  backend_ptr->Complete(&first);
  backend_ptr->Complete(&second);

  EXPECT_EQ(backend_ptr->RequeuedIds(), (std::vector<int>{1}));

  const auto packet = camera.GetData();
  ASSERT_TRUE(packet.ok());
  EXPECT_EQ(packet->image().data(), std::string(12, 0x22));
  EXPECT_EQ(backend_ptr->RequeuedIds(), (std::vector<int>{1, 2}));
  EXPECT_TRUE(camera.Teardown().ok());
}

TEST(LibcameraCameraTest, PreservesReceiptTimestampsAcrossDelayedRead) {
  auto backend = std::make_unique<FakeLibcameraBackend>();
  auto* backend_ptr = backend.get();
  std::atomic<double> robot_time{100.25};
  std::atomic<int64_t> steady_ns{50'000'000};
  LibcameraCamera camera(
      MakePerception(),
      std::move(backend),
      100ms,
      5ms,
      [&] { return robot_time.load(); },
      [&] {
        return std::chrono::steady_clock::time_point(std::chrono::nanoseconds(steady_ns.load()));
      });
  ASSERT_TRUE(camera.Init().ok());

  FakeRequest req(
      1, 10, std::vector<uint8_t>(12, 0x33), {LibcameraFrameMetadata::Status::kSuccess, 1, 12});
  backend_ptr->Complete(&req);

  robot_time.store(250.75);
  steady_ns.store(200'000'000);

  const auto packet = camera.GetData();
  ASSERT_TRUE(packet.ok());
  EXPECT_DOUBLE_EQ(packet->timestamp(), 100.25);
  EXPECT_EQ(packet->sample_metadata().host_receipt_steady_ns(), 50'000'000u);
  EXPECT_TRUE(camera.Teardown().ok());
}

TEST(LibcameraCameraTest, PropagatesRobotTimeFailureWithoutSubstitution) {
  auto backend = std::make_unique<FakeLibcameraBackend>();
  auto* backend_ptr = backend.get();
  LibcameraCamera camera(
      MakePerception(), std::move(backend), 100ms, 5ms, []() -> absl::StatusOr<double> {
        return absl::UnavailableError("clock offline");
      });
  ASSERT_TRUE(camera.Init().ok());

  FakeRequest req(
      1, 10, std::vector<uint8_t>(12, 0x44), {LibcameraFrameMetadata::Status::kSuccess, 1, 12});
  backend_ptr->Complete(&req);

  const auto packet = camera.GetData();
  EXPECT_EQ(packet.status().code(), absl::StatusCode::kUnavailable);
  EXPECT_EQ(backend_ptr->RequeuedIds(), (std::vector<int>{1}));
  EXPECT_TRUE(camera.Teardown().ok());
}

TEST(LibcameraCameraTest, SyncsDmaBufferAroundReadAndBeforeRequeue) {
  auto backend = std::make_unique<FakeLibcameraBackend>();
  auto* backend_ptr = backend.get();
  FakeRequest req(
      1, 42, std::vector<uint8_t>(12, 0x00), {LibcameraFrameMetadata::Status::kSuccess, 1, 12});
  backend_ptr->SetSyncHook([&](int, uint64_t flags) {
    if (flags == (DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ)) {
      std::fill(req.MutableData().begin(), req.MutableData().end(), 0x5A);
    }
  });
  LibcameraCamera camera(MakePerception(), std::move(backend), 100ms, 5ms, [] { return 1.0; });
  ASSERT_TRUE(camera.Init().ok());

  backend_ptr->Complete(&req);
  const auto packet = camera.GetData();
  ASSERT_TRUE(packet.ok());
  EXPECT_EQ(packet->image().data(), std::string(12, 0x5A));

  const auto sync_events = backend_ptr->SyncEvents();
  ASSERT_EQ(sync_events.size(), 2u);
  EXPECT_EQ(sync_events[0].fd, 42);
  EXPECT_EQ(sync_events[0].flags, static_cast<uint64_t>(DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ));
  EXPECT_EQ(sync_events[1].fd, 42);
  EXPECT_EQ(sync_events[1].flags, static_cast<uint64_t>(DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ));
  EXPECT_EQ(backend_ptr->Events(),
            (std::vector<std::string>{"sync_start:42", "sync_end:42", "requeue:1"}));
  EXPECT_TRUE(camera.Teardown().ok());
}

TEST(LibcameraCameraTest, HandlesDmaSyncStartAndEndFailures) {
  {
    auto backend = std::make_unique<FakeLibcameraBackend>();
    auto* backend_ptr = backend.get();
    backend_ptr->SetSyncStatuses(absl::InternalError("sync start failed"), absl::OkStatus());
    LibcameraCamera camera(MakePerception(), std::move(backend), 100ms, 5ms, [] { return 1.0; });
    ASSERT_TRUE(camera.Init().ok());

    FakeRequest req(
        1, 7, std::vector<uint8_t>(12, 0x66), {LibcameraFrameMetadata::Status::kSuccess, 1, 12});
    backend_ptr->Complete(&req);
    const auto packet = camera.GetData();
    EXPECT_EQ(packet.status().code(), absl::StatusCode::kInternal);
    EXPECT_NE(std::string(packet.status().message()).find("sync start failed"), std::string::npos);
    EXPECT_EQ(backend_ptr->Events(), (std::vector<std::string>{"sync_start:7", "requeue:1"}));
    EXPECT_TRUE(camera.Teardown().ok());
  }

  {
    auto backend = std::make_unique<FakeLibcameraBackend>();
    auto* backend_ptr = backend.get();
    backend_ptr->SetSyncStatuses(absl::OkStatus(), absl::InternalError("sync end failed"));
    LibcameraCamera camera(MakePerception(), std::move(backend), 100ms, 5ms, [] { return 1.0; });
    ASSERT_TRUE(camera.Init().ok());

    FakeRequest req(
        2, 8, std::vector<uint8_t>(12, 0x77), {LibcameraFrameMetadata::Status::kSuccess, 1, 12});
    backend_ptr->Complete(&req);
    const auto packet = camera.GetData();
    EXPECT_EQ(packet.status().code(), absl::StatusCode::kInternal);
    EXPECT_NE(std::string(packet.status().message()).find("sync end failed"), std::string::npos);
    EXPECT_EQ(backend_ptr->Events(), (std::vector<std::string>{"sync_start:8", "sync_end:8"}));
    EXPECT_TRUE(camera.Teardown().ok());
  }
}

TEST(LibcameraCameraTest, FormatsFrameErrorMetadataBeforeRequeue) {
  auto backend = std::make_unique<FakeLibcameraBackend>();
  auto* backend_ptr = backend.get();
  backend_ptr->SetRequeueHook([](LibcameraCompletedRequest* request) {
    auto* fake = static_cast<FakeRequest*>(request);
    fake->SetMetadata({LibcameraFrameMetadata::Status::kSuccess, 1, 12});
  });
  LibcameraCamera camera(MakePerception(), std::move(backend), 100ms, 5ms, [] { return 1.0; });
  ASSERT_TRUE(camera.Init().ok());

  FakeRequest req(
      1, 10, std::vector<uint8_t>(12, 0x88), {LibcameraFrameMetadata::Status::kCancelled, 0, 0});
  backend_ptr->Complete(&req);

  const auto packet = camera.GetData();
  EXPECT_EQ(packet.status().code(), absl::StatusCode::kInternal);
  const std::string message(packet.status().message());
  EXPECT_NE(message.find("status=" + std::to_string(static_cast<int>(
                                         LibcameraFrameMetadata::Status::kCancelled))),
            std::string::npos);
  EXPECT_NE(message.find("planes=0"), std::string::npos);
  EXPECT_EQ(backend_ptr->RequeuedIds(), (std::vector<int>{1}));
  EXPECT_TRUE(camera.Teardown().ok());
}

TEST(LibcameraCameraTest, ReinitializesCleanlyAfterErrorAndTeardown) {
  auto backend = std::make_unique<FakeLibcameraBackend>();
  auto* backend_ptr = backend.get();
  backend_ptr->SetStartStatus(absl::UnavailableError("busy"));
  LibcameraCamera camera(MakePerception(), std::move(backend), 100ms, 5ms, [] { return 42.0; });

  EXPECT_EQ(camera.Init().code(), absl::StatusCode::kUnavailable);
  EXPECT_TRUE(camera.Teardown().ok());

  backend_ptr->SetStartStatus(absl::OkStatus());
  ASSERT_TRUE(camera.Init().ok());

  FakeRequest req(
      1, 10, std::vector<uint8_t>(12, 0x99), {LibcameraFrameMetadata::Status::kSuccess, 1, 12});
  backend_ptr->Complete(&req);
  const auto packet = camera.GetData();
  ASSERT_TRUE(packet.ok());
  EXPECT_EQ(packet->image().data(), std::string(12, 0x99));

  ASSERT_TRUE(camera.Teardown().ok());
  ASSERT_TRUE(camera.Init().ok());
  EXPECT_EQ(backend_ptr->StartCalls(), 3);
  EXPECT_GE(backend_ptr->StopCalls(), 2);
  EXPECT_TRUE(camera.Teardown().ok());
}

TEST(LibcameraCameraTest, RetriesStartupAndBoundedTransientErrors) {
  auto backend = std::make_unique<FakeLibcameraBackend>();
  auto* backend_ptr = backend.get();
  LibcameraCamera camera(MakePerception(), std::move(backend), 100ms, 5ms, [] { return 5.0; });
  ASSERT_TRUE(camera.Init().ok());

  FakeRequest startup(
      1, 10, std::vector<uint8_t>(12, 0), {LibcameraFrameMetadata::Status::kStartup, 1, 0});
  FakeRequest err(
      2, 10, std::vector<uint8_t>(12, 0), {LibcameraFrameMetadata::Status::kError, 1, 0});
  FakeRequest good(
      3, 10, std::vector<uint8_t>(12, 0xAB), {LibcameraFrameMetadata::Status::kSuccess, 1, 12});

  backend_ptr->Complete(&startup);
  for (int i = 0; i < 8; ++i) {
    backend_ptr->Complete(&err);
  }
  EXPECT_EQ(backend_ptr->RequeuedIds().size(), 9u);

  backend_ptr->Complete(&err);
  const auto failed = camera.GetData();
  EXPECT_EQ(failed.status().code(), absl::StatusCode::kInternal);
  EXPECT_NE(std::string(failed.status().message())
                .find("status=" +
                      std::to_string(static_cast<int>(LibcameraFrameMetadata::Status::kError))),
            std::string::npos);

  ASSERT_TRUE(camera.Teardown().ok());
  ASSERT_TRUE(camera.Init().ok());
  backend_ptr->Complete(&good);
  const auto packet = camera.GetData();
  ASSERT_TRUE(packet.ok());
  EXPECT_EQ(packet->image().data(), std::string(12, 0xAB));
  EXPECT_TRUE(camera.Teardown().ok());
}

}  // namespace
}  // namespace robot::perception
