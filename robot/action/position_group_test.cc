#include "robot/action/position_group.h"

#include <chrono>
#include <limits>
#include <string>

#include "gtest/gtest.h"
#include "robot/board/feetech_bus/feetech_test_utils.h"
#include "robot/comm/factory/comm_factory.h"

namespace robot::action {
namespace {

using namespace std::chrono_literals;
using State = PositionGroup::State;
using Clock = PositionGroup::Clock;

class PositionGroupTest : public testing::Test {
 protected:
  void SetUp() override {
    now = {};
    step = {};
    config.set_board_type(board::MOCK);
    config.set_name("arm");
    for (int id : {1, 2}) {
      auto* channel = config.add_channels();
      channel->set_index(id);
      channel->set_drive(board::SERVO_BUS_UART);
      auto& actuator = bindings.emplace_back().actuator;
      actuator.set_actuator_name("motor" + std::to_string(id));
      actuator.set_board_name(config.name());
      actuator.set_channel(id);
      actuator.set_motor_type(MOTOR_STS3215);
      actuator.set_operational_upper_limit(2048);
      actuator.mutable_sts3215_config()->set_move_speed(100);
    }
  }

  void TearDown() override {
    comm::CommFactory::SetCommTransportFactoryForTesting(nullptr);
  }

  void UseFeetech() {
    comm::CommFactory::SetCommTransportFactoryForTesting(
        [this](const auto&) -> absl::StatusOr<comm::CommTransport> {
          return comm::CommTransport{std::static_pointer_cast<comm::MessageTransport>(wire)};
        });
    config.set_board_type(board::FEETECH_BUS);
    config.mutable_comm()->set_comm_type(comm::SERIAL);
    config.mutable_comm()->set_transport_type(comm::MESSAGE);
    auto* serial = config.mutable_comm()->mutable_serial_config();
    serial->set_port("/offline/arm");
    serial->set_baudrate(1000000);
    serial->set_message_adapter(comm::CALLER_SIZED);
    for (auto& channel : *config.mutable_channels()) {
      channel.mutable_servo_bus()->set_servo_id(channel.index());
      wire->Identify(channel.index());
    }
  }

  std::shared_ptr<board::FakeFeetechBus> wire = std::make_shared<board::FakeFeetechBus>();

  static Clock::time_point Time() {
    const auto result = now;
    now += step;
    return result;
  }

  inline static Clock::time_point now;
  inline static Clock::duration step;
  board::Board config;
  std::vector<PositionGroup::Binding> bindings;
};

TEST_F(PositionGroupTest, RequiresExclusiveOwnershipAndDeliberateRearmAfterInvalidInput) {
  PositionGroup group(config, bindings, 10ms, Time);
  PositionGroup other(config, bindings, 10ms, Time);
  EXPECT_FALSE(group.Arm().ok());
  ASSERT_TRUE(group.Open().ok());
  EXPECT_FALSE(other.Open().ok());
  EXPECT_FALSE(other.Arm().ok());
  EXPECT_FALSE(group.Write({0.5, 1.0}).ok());
  ASSERT_TRUE(group.Arm().ok());
  ASSERT_TRUE(group.Write({0.5, 1.0}).ok());
  ASSERT_TRUE(group.Read().ok());
  EXPECT_NEAR(group.positions_rad()[1], 1.0, 1e-6);
  const auto status = group.Write({0.2, std::numeric_limits<double>::infinity()});
  EXPECT_TRUE(absl::IsInvalidArgument(status)) << status;
  EXPECT_NE(status.message().find("motor2"), std::string::npos);
  EXPECT_EQ(group.state(), State::kFaulted);
  EXPECT_TRUE(group.Disarm().ok());
  EXPECT_FALSE(group.Arm().ok());
  EXPECT_FALSE(group.Read().ok());
  EXPECT_FALSE(group.Write({0.2, 0.3}).ok());
  EXPECT_FALSE(other.Open().ok());
  ASSERT_TRUE(group.Close().ok());
  ASSERT_TRUE(other.Open().ok());
  EXPECT_FALSE(group.Open().ok());
  ASSERT_TRUE(other.Close().ok());
  ASSERT_TRUE(group.Open().ok());
  EXPECT_FALSE(group.Write({0.2, 0.3}).ok());
  ASSERT_TRUE(group.Arm().ok());
  EXPECT_TRUE(group.Write({0.2, 0.3}).ok());
}

TEST_F(PositionGroupTest, ExternalFaultSurvivesDisarmUntilTheSessionIsReopened) {
  PositionGroup group(config, bindings, 10ms, Time);
  const auto cause = absl::FailedPreconditionError("Control ownership lost");
  for (bool armed : {false, true}) {
    ASSERT_TRUE(group.Open().ok());
    if (armed) {
      ASSERT_TRUE(group.Arm().ok());
    }
    const auto status = group.Inhibit(cause);
    EXPECT_EQ(status.code(), cause.code());
    EXPECT_NE(status.message().find(cause.message()), std::string::npos);
    EXPECT_EQ(group.state(), State::kFaulted);
    EXPECT_TRUE(group.Disarm().ok());
    EXPECT_FALSE(group.Arm().ok());
    EXPECT_FALSE(group.Write({0.5, 1.0}).ok());
    ASSERT_TRUE(group.Close().ok());
  }
  ASSERT_TRUE(group.Open().ok());
  ASSERT_TRUE(group.Arm().ok());
  EXPECT_TRUE(absl::IsInvalidArgument(group.Inhibit(absl::OkStatus())));
  EXPECT_EQ(group.state(), State::kFaulted);
}

TEST_F(PositionGroupTest, ACompleteSampleAdmitsAtMostOneBatchBeforeItsDeadline) {
  PositionGroup group(config, bindings, 10ms, Time);
  ASSERT_TRUE(group.Open().ok());
  ASSERT_TRUE(group.Arm().ok());
  now += 10ms - 1ns;
  ASSERT_TRUE(group.Write({0.5, 1.0}).ok());
  EXPECT_TRUE(absl::IsDeadlineExceeded(group.Write({0.1, 0.2})));
  EXPECT_EQ(group.state(), State::kFaulted);
  ASSERT_TRUE(group.Close().ok());
  ASSERT_TRUE(group.Open().ok());
  ASSERT_TRUE(group.Arm().ok());
  now += 10ms;
  const auto stale = group.Write({0.1, 0.2});
  EXPECT_TRUE(absl::IsDeadlineExceeded(stale));
  EXPECT_NE(stale.message().find("after 0 writes"), std::string::npos);
  EXPECT_FALSE(group.Arm().ok());
}

TEST_F(PositionGroupTest, LateFeedbackCannotReplaceTheLastCompleteSampleOrRearm) {
  PositionGroup group(config, bindings, 10ms, Time);
  ASSERT_TRUE(group.Open().ok());
  ASSERT_TRUE(group.Arm().ok());
  ASSERT_TRUE(group.Write({0.5, 1.0}).ok());
  step = 10ms;
  EXPECT_TRUE(absl::IsDeadlineExceeded(group.Read()));
  EXPECT_DOUBLE_EQ(group.positions_rad()[1], 0);
  EXPECT_FALSE(group.Arm().ok());
  ASSERT_TRUE(group.Close().ok());
  EXPECT_TRUE(absl::IsDeadlineExceeded(group.Open()));
  EXPECT_FALSE(group.Arm().ok());
  step = {};
  ASSERT_TRUE(group.Open().ok());
  EXPECT_TRUE(group.Arm().ok());
}

TEST_F(PositionGroupTest, ExpiredFirstReadDisablesBothMotorsBeforePollingTheSecond) {
  UseFeetech();
  PositionGroup group(config, bindings, 10ms, Time);
  wire->Reply(1, {0, 4});
  wire->Reply(2, {0, 3});
  ASSERT_TRUE(group.Open().ok());
  wire->Hold(1, 1024, 100);
  wire->Hold(2, 768, 100);
  wire->Reply(1, {0, 4});
  wire->Reply(2, {0, 3});
  ASSERT_TRUE(group.Arm().ok());
  const auto previous = group.positions_rad();
  const auto before = wire->written_.size();
  wire->Reply(1, {0, 2});
  wire->Reply(2);
  wire->Reply(1);
  step = 10ms;
  const auto late = group.Read();
  EXPECT_TRUE(absl::IsDeadlineExceeded(late)) << late;
  EXPECT_EQ(group.positions_rad(), previous);
  EXPECT_EQ(group.state(), State::kFaulted);
  EXPECT_EQ(wire->written_.size(), before + 3);
}

TEST_F(PositionGroupTest, InhibitsRemainingWritesAndLatchesAnOverrunEvenOnTheLastWrite) {
  for (int completed : {1, 2}) {
    PositionGroup group(config, bindings, 10ms, Time);
    ASSERT_TRUE(group.Open().ok());
    ASSERT_TRUE(group.Arm().ok());
    step = 10ms / completed;
    const auto late = group.Write({0.5, 1.0});
    EXPECT_TRUE(absl::IsDeadlineExceeded(late)) << late;
    EXPECT_NE(late.message().find("after " + std::to_string(completed) + " writes"),
              std::string::npos);
    EXPECT_NE(late.message().find("group disable attempts=2"), std::string::npos);
    EXPECT_EQ(group.state(), State::kFaulted);
    EXPECT_FALSE(group.Write({0.1, 0.2}).ok());
    step = {};
  }
}

TEST_F(PositionGroupTest, FailedHoldSeparatesChannelRollbackFromGroupDisableAttempts) {
  UseFeetech();
  PositionGroup group(config, bindings, 10ms, Time);
  wire->Reply(1, {0, 4});
  wire->Reply(2, {0, 3});
  ASSERT_TRUE(group.Open().ok());
  wire->Hold(1, 1024, 100);
  wire->HoldPreflight(2, 768);
  wire->Reply(2);
  wire->Reply(2, {0, 3, 0, 0, 90, 0});
  wire->Reply(2, {0, 3, 0, 0});
  wire->Reply(2);
  wire->Reply(1);
  const auto failed = group.Arm();
  EXPECT_NE(failed.message().find("channel rollback disable succeeded"), std::string::npos)
      << failed;
  EXPECT_NE(failed.message().find("group disable attempts=1"), std::string::npos);
  EXPECT_EQ(group.state(), State::kFaulted);
}

TEST_F(PositionGroupTest, UnconfirmedFirstHoldRollbackIsReportedEvenWithNoArmedPeers) {
  UseFeetech();
  PositionGroup group(config, bindings, 10ms, Time);
  wire->Reply(1, {0, 4});
  wire->Reply(2, {0, 3});
  ASSERT_TRUE(group.Open().ok());
  wire->HoldPreflight(1, 1024);
  wire->QueueResponse({});
  const auto failed = group.Arm();
  EXPECT_NE(failed.message().find("channel rollback disable unconfirmed"), std::string::npos)
      << failed;
  EXPECT_NE(failed.message().find("group disable attempts=0"), std::string::npos);
  EXPECT_EQ(wire->write_calls_, 1);
  EXPECT_EQ(group.state(), State::kRestartRequired);
}

TEST_F(PositionGroupTest, LostSecondReplyReportsUncertaintyAndForbidsReuse) {
  UseFeetech();
  PositionGroup group(config, bindings, 10ms, Time);
  wire->Reply(1, {0, 4});
  wire->Reply(2, {0, 3});
  ASSERT_TRUE(group.Open().ok());
  wire->Hold(1, 1024, 100);
  wire->Hold(2, 768, 100);
  wire->Reply(1, {0, 4});
  wire->Reply(2, {0, 3});
  ASSERT_TRUE(group.Arm().ok());
  wire->Reply(1);
  wire->QueueResponse({});
  const auto lost = group.Write({0.5, 1.0});
  EXPECT_FALSE(lost.ok());
  EXPECT_NE(lost.message().find("motor2 write outcome unknown after 1"), std::string::npos) << lost;
  EXPECT_NE(lost.message().find("group disable attempts=2"), std::string::npos);
  EXPECT_NE(lost.message().find("hardware state unknown"), std::string::npos);
  EXPECT_NE(lost.message().find("motor1:"), std::string::npos);
  EXPECT_NE(lost.message().find("motor2:"), std::string::npos);
  EXPECT_EQ(group.state(), State::kRestartRequired);
  const auto packets = wire->written_.size();
  EXPECT_FALSE(group.Inhibit(absl::CancelledError("Control stopped")).ok());
  EXPECT_EQ(group.state(), State::kRestartRequired);
  EXPECT_FALSE(group.Disarm().ok());
  EXPECT_FALSE(group.Close().ok());
  EXPECT_EQ(wire->written_.size(), packets);
  EXPECT_FALSE(group.Open().ok());
  EXPECT_FALSE(group.Arm().ok());
  EXPECT_EQ(wire.use_count(), 1);
}

}  // namespace
}  // namespace robot::action
