#include "robot/board/arduino/arduino_board.h"

#include "gtest/gtest.h"
#include "robot/board/joshua_wire/testing/board_config.h"
#include "robot/board/joshua_wire/testing/fake_joshua_wire_transport.h"
#include "robot/comm/factory/comm_factory.h"

namespace robot::board {
namespace {

class ArduinoBoardTest : public ::testing::Test {
 protected:
  std::shared_ptr<FakeJoshuaWireTransport> transport = std::make_shared<FakeJoshuaWireTransport>();
  void SetUp() override {
    robot::comm::CommFactory::SetCommTransportFactoryForTesting(
        [this](const robot::comm::Comm&) -> absl::StatusOr<robot::comm::CommTransport> {
          return robot::comm::CommTransport{
              std::static_pointer_cast<robot::comm::MessageTransport>(transport)};
        });
  }
  void TearDown() override {
    robot::comm::CommFactory::SetCommTransportFactoryForTesting(nullptr);
  }
};

TEST_F(ArduinoBoardTest, CurrentEndpointDiscoversConfiguresAndControlsWithoutAutomaticEnable) {
  ArduinoBoard board;
  const auto status = board.Init(MakeStepDirBoardConfig(ARDUINO_UNO));
  ASSERT_TRUE(status.ok()) << status;
  EXPECT_TRUE(transport->channel.configured);
  EXPECT_FALSE(transport->channel.enabled);
  auto channel = board.OpenChannel(0);
  ASSERT_TRUE(channel.ok());
  EXPECT_TRUE((*channel)->Enable().ok());
  EXPECT_TRUE((*channel)->SetTarget(TargetMode::kPosition, 42).ok());
  auto feedback = (*channel)->ReadFeedback();
  ASSERT_TRUE(feedback.ok()) << feedback.status();
  EXPECT_EQ(feedback->position, 42);
  EXPECT_TRUE(board.Teardown().ok());
  EXPECT_FALSE(transport->channel.enabled);
}

TEST_F(ArduinoBoardTest, RejectsWrongBoardBindingBeforeOpeningTransport) {
  ArduinoBoard board;
  EXPECT_EQ(board.Init(MakeStepDirBoardConfig(MOCK)).code(), absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(transport->exchange_calls_, 0);
}

TEST_F(ArduinoBoardTest, RejectsCallerSizedAdapterBeforeOpeningTransport) {
  auto config = MakeStepDirBoardConfig(ARDUINO_UNO);
  config.mutable_comm()->mutable_serial_config()->set_message_adapter(robot::comm::CALLER_SIZED);
  ArduinoBoard board;
  EXPECT_EQ(board.Init(config).code(), absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(transport->exchange_calls_, 0);
}

TEST_F(ArduinoBoardTest, RejectsRetiredWireRevisionWithoutConfiguringOutputs) {
  transport->channel.runtime.identity.protocol_min = 1;
  transport->channel.runtime.identity.protocol_max = 1;
  ArduinoBoard board;
  EXPECT_EQ(board.Init(MakeStepDirBoardConfig(ARDUINO_UNO)).code(),
            absl::StatusCode::kFailedPrecondition);
  EXPECT_FALSE(transport->channel.configured);
}

}  // namespace
}  // namespace robot::board
