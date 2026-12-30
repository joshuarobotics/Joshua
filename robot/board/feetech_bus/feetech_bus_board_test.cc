#include "robot/board/feetech_bus/feetech_bus_board.h"

#include <algorithm>
#include <memory>

#include "absl/status/status.h"
#include "gtest/gtest.h"
#include "robot/board/feetech_bus/feetech_protocol.h"
#include "robot/board/feetech_bus/feetech_test_utils.h"
#include "robot/board/proto/board.pb.h"
#include "robot/comm/factory/comm_factory.h"
#include "robot/comm/proto/comm.pb.h"

namespace robot::board {
namespace {

robot::board::Board MakeArmBusBoard() {
  robot::board::Board board;
  board.set_name("arm_bus");
  board.set_board_type(robot::board::BoardType::FEETECH_BUS);
  auto* comm = board.mutable_comm();
  comm->set_comm_type(robot::comm::CommType::SERIAL);
  comm->set_transport_type(robot::comm::TransportType::MESSAGE);
  comm->mutable_serial_config()->set_port("/dev/ttyACM0");
  comm->mutable_serial_config()->set_baudrate(1000000);
  comm->mutable_serial_config()->set_message_adapter(robot::comm::CALLER_SIZED);

  auto* channel = board.add_channels();
  channel->set_index(1);
  channel->set_drive(robot::board::DriveInterface::SERVO_BUS_UART);
  channel->mutable_servo_bus()->set_servo_id(5);
  channel->mutable_servo_bus()->set_move_time_ms(40);
  return board;
}

class FeetechBusBoardTest : public ::testing::Test {
 protected:
  void SetUp() override {
    transport_ = std::make_shared<FakeFeetechBus>();
    robot::comm::CommFactory::SetCommTransportFactoryForTesting(
        [this](const robot::comm::Comm&) -> absl::StatusOr<robot::comm::CommTransport> {
          ++transport_creations_;
          return robot::comm::CommTransport{
              std::static_pointer_cast<robot::comm::MessageTransport>(transport_)};
        });
  }

  void TearDown() override {
    robot::comm::CommFactory::SetCommTransportFactoryForTesting(nullptr);
  }

  // Identification also discovers each servo's write-reply policy.
  void QueueIdentifyAcks(uint8_t servo_id, uint8_t return_level = 1) {
    transport_->QueueResponse(MakeStatusResponse(servo_id, /*error=*/0, {}));
    transport_->QueueResponse(MakeStatusResponse(servo_id, /*error=*/0, {0x0F, 0x03}));
    transport_->QueueResponse(MakeStatusResponse(servo_id, /*error=*/0, {return_level}));
  }

  int transport_creations_ = 0;
  std::shared_ptr<FakeFeetechBus> transport_;
};

TEST_F(FeetechBusBoardTest, InitIdentifiesEveryConfiguredServo) {
  QueueIdentifyAcks(5);
  FeetechBusBoard board;

  auto status = board.Init(MakeArmBusBoard());

  EXPECT_TRUE(status.ok()) << status;
  EXPECT_EQ(transport_->exchange_calls_, 3);
}

TEST_F(FeetechBusBoardTest, InitRejectsMovementTimeOverflowBeforeIdentification) {
  auto config = MakeArmBusBoard();
  config.mutable_channels(0)->mutable_servo_bus()->set_move_time_ms(65536);
  FeetechBusBoard board;
  EXPECT_EQ(board.Init(config).code(), absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(transport_->exchange_calls_, 0);
  config.mutable_channels(0)->mutable_servo_bus()->set_move_time_ms(65535);
  QueueIdentifyAcks(5);
  EXPECT_TRUE(board.Init(config).ok());
}

TEST_F(FeetechBusBoardTest, InitFailsWhenServoDoesNotRespond) {
  // No queued responses: FakeCallerSizedMessageTransport::SendAndReceive returns zero bytes.
  FeetechBusBoard board;

  auto status = board.Init(MakeArmBusBoard());

  EXPECT_EQ(status.code(), absl::StatusCode::kUnavailable);
}

TEST_F(FeetechBusBoardTest, InitRejectsWrongBoardType) {
  auto config = MakeArmBusBoard();
  config.set_board_type(robot::board::BoardType::MOCK);
  FeetechBusBoard board;

  EXPECT_EQ(board.Init(config).code(), absl::StatusCode::kInvalidArgument);
}

TEST_F(FeetechBusBoardTest, InitRejectsMissingBaudrateBeforeCreatingTransport) {
  auto config = MakeArmBusBoard();
  config.mutable_comm()->mutable_serial_config()->clear_baudrate();
  FeetechBusBoard board;
  EXPECT_EQ(board.Init(config).code(), absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(transport_creations_, 0);
  EXPECT_EQ(transport_->exchange_calls_, 0);
}

TEST_F(FeetechBusBoardTest, InitRejectsWrongSerialAdapterBeforeSending) {
  for (auto adapter : {robot::comm::SERIAL_MESSAGE_ADAPTER_UNSPECIFIED, robot::comm::JOSHUA_WIRE}) {
    auto config = MakeArmBusBoard();
    config.mutable_comm()->mutable_serial_config()->set_message_adapter(adapter);
    FeetechBusBoard board;
    EXPECT_EQ(board.Init(config).code(), absl::StatusCode::kInvalidArgument);
    EXPECT_EQ(transport_->exchange_calls_, 0);
  }
}

TEST_F(FeetechBusBoardTest, InitRejectsNonServoBusDrive) {
  auto config = MakeArmBusBoard();
  config.mutable_channels(0)->set_drive(robot::board::DriveInterface::STEP_DIR);
  FeetechBusBoard board;

  EXPECT_EQ(board.Init(config).code(), absl::StatusCode::kInvalidArgument);
}

TEST_F(FeetechBusBoardTest, RejectsInvalidServoIdsBeforeIdentifyingAnyChannel) {
  auto config = MakeArmBusBoard();
  auto* channel = config.add_channels();
  channel->set_index(2);
  channel->set_drive(robot::board::SERVO_BUS_UART);
  for (auto id : {0u, 254u, 255u, 256u, 257u}) {
    channel->mutable_servo_bus()->set_servo_id(id);
    FeetechBusBoard board;
    EXPECT_EQ(board.Init(config).code(), absl::StatusCode::kInvalidArgument) << id;
    EXPECT_EQ(transport_->exchange_calls_, 0);
  }
  channel->mutable_servo_bus()->set_servo_id(253);
  QueueIdentifyAcks(5);
  QueueIdentifyAcks(253);
  FeetechBusBoard board;
  EXPECT_TRUE(board.Init(config).ok());
}

TEST_F(FeetechBusBoardTest, RejectsDuplicateIndexBeforeCreatingTransport) {
  auto config = MakeArmBusBoard();
  auto* second = config.add_channels();
  *second = config.channels(0);
  second->mutable_servo_bus()->set_servo_id(6);
  QueueIdentifyAcks(5);
  QueueIdentifyAcks(6);
  FeetechBusBoard board;
  EXPECT_EQ(board.Init(config).code(), absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(transport_creations_, 0);
  EXPECT_EQ(transport_->exchange_calls_, 0);
  second->set_index(2);
  ASSERT_TRUE(board.Init(config).ok());
  EXPECT_EQ(transport_creations_, 1);
  EXPECT_EQ(transport_->exchange_calls_, 6);
}

TEST_F(FeetechBusBoardTest, InitRejectsDuplicateServoId) {
  auto config = MakeArmBusBoard();
  auto* channel = config.add_channels();
  channel->set_index(2);
  channel->set_drive(robot::board::DriveInterface::SERVO_BUS_UART);
  channel->mutable_servo_bus()->set_servo_id(5);  // Same id as channel 1.
  FeetechBusBoard board;

  EXPECT_EQ(board.Init(config).code(), absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(transport_creations_, 0);
  EXPECT_EQ(transport_->exchange_calls_, 0);
}

TEST_F(FeetechBusBoardTest, OpenChannelEnableWritesTorqueEnableRegister) {
  QueueIdentifyAcks(5);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());

  auto channel = board.OpenChannel(1);
  ASSERT_TRUE(channel.ok()) << channel.status();
  transport_->QueueResponse(MakeStatusResponse(5, 0, {}));
  ASSERT_TRUE((*channel)->Enable().ok());

  EXPECT_EQ(transport_->last_written_,
            (std::vector<uint8_t>{0xFF, 0xFF, 0x05, 0x04, 0x03, 0x28, 0x01, 0xCA}));
}

TEST_F(FeetechBusBoardTest, SetTargetPositionBundlesStagedSpeedAndConfiguredMoveTime) {
  QueueIdentifyAcks(5);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());
  auto channel = board.OpenChannel(1);
  ASSERT_TRUE(channel.ok());

  ASSERT_TRUE((*channel)->SetTarget(TargetMode::kVelocity, 3000.0f).ok());
  transport_->QueueResponse(MakeStatusResponse(5, 0, {}));
  ASSERT_TRUE((*channel)->SetTarget(TargetMode::kPosition, 2070.0f).ok());

  // position=2070 (0x0816), move_time_ms=40 (0x0028), speed=3000 (0x0BB8).
  auto written = transport_->last_written_;
  ASSERT_EQ(written.size(), 13u);
  EXPECT_EQ(written[6], 0x16);
  EXPECT_EQ(written[7], 0x08);
  EXPECT_EQ(written[8], 0x28);
  EXPECT_EQ(written[9], 0x00);
  EXPECT_EQ(written[10], 0xB8);
  EXPECT_EQ(written[11], 0x0B);
}

TEST_F(FeetechBusBoardTest, SetTargetTorqueIsUnimplemented) {
  QueueIdentifyAcks(5);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());
  auto channel = board.OpenChannel(1);
  ASSERT_TRUE(channel.ok());

  EXPECT_EQ((*channel)->SetTarget(TargetMode::kTorque, 1.0f).code(),
            absl::StatusCode::kUnimplemented);
}

TEST_F(FeetechBusBoardTest, WritesConsumeAndValidateAcknowledgmentsWithoutRetrying) {
  auto corrupt = MakeStatusResponse(5, 0, {});
  corrupt.back() ^= 1;
  for (const auto& reply : {MakeStatusResponse(6, 0, {}),
                            MakeStatusResponse(5, 0x20, {}),
                            MakeStatusResponse(5, 0, {1}),
                            corrupt}) {
    QueueIdentifyAcks(5);
    FeetechBusBoard board;
    ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());
    auto channel = board.OpenChannel(1);
    ASSERT_TRUE(channel.ok());
    transport_->QueueResponse(reply);
    const auto exchanges = transport_->exchange_calls_;
    EXPECT_FALSE((*channel)->Disable().ok());
    EXPECT_EQ(transport_->exchange_calls_, exchanges + 1);
    EXPECT_EQ((*channel)->Enable().code(), absl::StatusCode::kFailedPrecondition);
    EXPECT_EQ((*channel)->ReadFeedback().status().code(), absl::StatusCode::kFailedPrecondition);
    // Even a subsequent valid reply must not revive this generation.
    transport_->QueueResponse(MakeStatusResponse(5, 0, {}));
    EXPECT_EQ((*channel)->Disable().code(), absl::StatusCode::kFailedPrecondition);
    EXPECT_EQ(transport_->exchange_calls_, exchanges + 1);
    transport_->queued_responses_.clear();
  }
  EXPECT_EQ(transport_->write_calls_, 4);  // Only unconfirmed best-effort disables.
}

TEST_F(FeetechBusBoardTest, LostWriteReplyLatchesFaultAndReportsBestEffortDisableAsUnconfirmed) {
  QueueIdentifyAcks(5);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());
  auto channel = board.OpenChannel(1);
  ASSERT_TRUE(channel.ok());
  transport_->exchange_status_ = absl::DeadlineExceededError("Lost write acknowledgment");
  EXPECT_EQ((*channel)->SetTarget(TargetMode::kPosition, 2070).code(),
            absl::StatusCode::kDeadlineExceeded);
  transport_->exchange_status_ = absl::OkStatus();
  auto disabled = (*channel)->Disable();
  EXPECT_EQ(disabled.code(), absl::StatusCode::kFailedPrecondition);
  EXPECT_NE(disabled.message().find("unconfirmed"), std::string::npos);
  EXPECT_EQ(transport_->last_written_, feetech::BuildWritePacket(5, 40, {0}));
  EXPECT_EQ((*channel)->SetTarget(TargetMode::kVelocity, 100).code(),
            absl::StatusCode::kFailedPrecondition);
  EXPECT_EQ((*channel)->Enable().code(), absl::StatusCode::kFailedPrecondition);
  transport_->write_status_ = absl::UnavailableError("Disconnected");
  disabled = (*channel)->Disable();
  EXPECT_EQ(disabled.code(), absl::StatusCode::kUnavailable);
  EXPECT_NE(disabled.message().find("unconfirmed"), std::string::npos);
  EXPECT_EQ(transport_->exchange_calls_, 4);  // Three discovery reads and one write.
  EXPECT_EQ(transport_->write_calls_, 2);
}

TEST_F(FeetechBusBoardTest, ReturnLevelZeroKeepsWritesSendOnly) {
  QueueIdentifyAcks(5, 0);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());
  auto channel = board.OpenChannel(1);
  ASSERT_TRUE(channel.ok());
  EXPECT_TRUE((*channel)->Enable().ok());
  EXPECT_TRUE((*channel)->Disable().ok());
  EXPECT_TRUE((*channel)->SetTarget(TargetMode::kPosition, 2070).ok());
  EXPECT_EQ(transport_->exchange_calls_, 3);
  EXPECT_EQ(transport_->write_calls_, 3);
  transport_->write_status_ = absl::UnavailableError("Disconnected");
  EXPECT_EQ((*channel)->Disable().code(), absl::StatusCode::kUnavailable);
  transport_->write_status_ = absl::OkStatus();
  EXPECT_EQ((*channel)->Enable().code(), absl::StatusCode::kFailedPrecondition);
  EXPECT_EQ((*channel)->Disable().code(), absl::StatusCode::kFailedPrecondition);
  EXPECT_EQ(transport_->exchange_calls_, 3);
  EXPECT_EQ(transport_->write_calls_, 5);
}

TEST_F(FeetechBusBoardTest, InvalidReturnLevelFailsBeforeAnyWrites) {
  QueueIdentifyAcks(5, 2);
  FeetechBusBoard board;
  EXPECT_EQ(board.Init(MakeArmBusBoard()).code(), absl::StatusCode::kFailedPrecondition);
  EXPECT_EQ(transport_->write_calls_, 0);
}

TEST_F(FeetechBusBoardTest, SendOnlyHoldRequiresTorqueOffReadbackBeforeReuse) {
  transport_->Identify(5, 0);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());
  auto channel = board.OpenChannel(1).value();
  transport_->Hold(5, 2048, 100, 0);
  ASSERT_TRUE(channel->EnableAtPresentPosition(1700, 2300, 100).ok());
  transport_->Reply(5, {0});
  EXPECT_TRUE(channel->Disable().ok());
  EXPECT_EQ(transport_->last_written_, feetech::BuildReadPacket(5, feetech::kRegTorqueEnable, 1));
  transport_->Hold(5, 2048, 100, 0);
  ASSERT_TRUE(channel->EnableAtPresentPosition(1700, 2300, 100).ok());
  transport_->QueueResponse({});
  EXPECT_FALSE(channel->Disable().ok());
  EXPECT_FALSE(channel->SetTarget(TargetMode::kPosition, 2100).ok());
  EXPECT_EQ(transport_->write_calls_, 4);
}

TEST_F(FeetechBusBoardTest, InsufficientReadbackBudgetRejectsHoldWithoutSendingAnything) {
  QueueIdentifyAcks(5);
  auto config = MakeArmBusBoard();
  config.mutable_comm()->mutable_serial_config()->mutable_io_policy()->set_max_transfer_bytes(19);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(config).ok());
  auto channel = board.OpenChannel(1).value();
  const auto calls = transport_->written_.size();
  EXPECT_EQ(channel->EnableAtPresentPosition(1700, 2300, 100).code(),
            absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(transport_->written_.size(), calls);
}

TEST_F(FeetechBusBoardTest, PositionHoldRestoresConfiguredSpeedAfterZeroSpeedAndDisable) {
  QueueIdentifyAcks(5);
  FeetechBusBoard board;
  auto config = MakeArmBusBoard();
  config.mutable_comm()->mutable_serial_config()->mutable_io_policy()->set_max_transfer_bytes(20);
  ASSERT_TRUE(board.Init(config).ok());
  auto channel = board.OpenChannel(1).value();
  ASSERT_TRUE(channel->SetTarget(TargetMode::kVelocity, 0).ok());
  auto reply = [&](std::vector<uint8_t> data) {
    transport_->QueueResponse(MakeStatusResponse(5, 0, data));
  };
  reply({});
  ASSERT_TRUE(channel->Disable().ok());
  reply({9, 3});
  reply({0});
  reply({0, 0, 255, 15});
  reply({0});
  reply({0, 8, 0, 0});
  reply({});
  reply({0, 8, 40, 0, 100, 0});
  reply({0, 8, 0, 0});
  reply({1});
  ASSERT_TRUE(channel->EnableAtPresentPosition(1700, 2300, 100).ok());
  const auto hold = feetech::BuildWritePacket(5, feetech::kRegGoalPosition, {0, 8, 40, 0, 100, 0});
  EXPECT_EQ(std::count(transport_->written_.begin(), transport_->written_.end(), hold), 1);
  reply({});
  ASSERT_TRUE(channel->SetTarget(TargetMode::kPosition, 2049).ok());
  EXPECT_EQ(transport_->last_written_,
            feetech::BuildWritePacket(5, feetech::kRegGoalPosition, {1, 8, 40, 0, 100, 0}));
}

TEST_F(FeetechBusBoardTest, FailedFeedbackPreservesPollingButBlocksPositionHold) {
  QueueIdentifyAcks(5);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());
  auto channel = board.OpenChannel(1);
  ASSERT_TRUE(channel.ok());
  ASSERT_TRUE((*channel)->SetTarget(TargetMode::kVelocity, 100).ok());
  EXPECT_FALSE((*channel)->ReadFeedback().ok());
  transport_->QueueResponse(MakeStatusResponse(5, 0, {0x14, 0x07}));
  ASSERT_TRUE((*channel)->ReadFeedback().ok());
  const auto calls = transport_->written_.size();
  EXPECT_EQ((*channel)->EnableAtPresentPosition(1700, 2300, 100).code(),
            absl::StatusCode::kFailedPrecondition);
  EXPECT_EQ(transport_->written_.size(), calls);
}

TEST_F(FeetechBusBoardTest, FailedPositionHoldReadRetiresBusAndAllowsBestEffortStop) {
  QueueIdentifyAcks(5);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());
  auto channel = board.OpenChannel(1);
  ASSERT_TRUE(channel.ok());
  ASSERT_TRUE((*channel)->SetTarget(TargetMode::kVelocity, 100).ok());
  transport_->QueueResponse(MakeStatusResponse(6, 0, {9, 3}));
  EXPECT_FALSE((*channel)->EnableAtPresentPosition(1700, 2300, 100).ok());
  const auto calls = transport_->written_.size();
  EXPECT_FALSE((*channel)->SetTarget(TargetMode::kPosition, 1820).ok());
  EXPECT_EQ(transport_->written_.size(), calls);
  EXPECT_FALSE((*channel)->Disable().ok());
  EXPECT_EQ(transport_->last_written_, feetech::BuildWritePacket(5, 40, {0}));
}

TEST_F(FeetechBusBoardTest, ReadFeedbackDecodesPresentPosition) {
  QueueIdentifyAcks(5);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());
  auto channel = board.OpenChannel(1);
  ASSERT_TRUE(channel.ok());

  transport_->QueueResponse(MakeStatusResponse(5, /*error=*/0, {0x16, 0x08}));  // 2070.

  auto feedback = (*channel)->ReadFeedback();

  ASSERT_TRUE(feedback.ok()) << feedback.status();
  EXPECT_FLOAT_EQ(feedback->position, 2070.0f);
}

TEST_F(FeetechBusBoardTest, OpenChannelOutOfRangeIsNotFound) {
  QueueIdentifyAcks(5);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());

  auto channel = board.OpenChannel(9);

  EXPECT_EQ(channel.status().code(), absl::StatusCode::kNotFound);
}

TEST_F(FeetechBusBoardTest, TeardownDropsChannels) {
  QueueIdentifyAcks(5);
  FeetechBusBoard board;
  ASSERT_TRUE(board.Init(MakeArmBusBoard()).ok());

  ASSERT_TRUE(board.Teardown().ok());

  EXPECT_EQ(board.OpenChannel(1).status().code(), absl::StatusCode::kFailedPrecondition);
}

}  // namespace
}  // namespace robot::board
