#include "robot/action/motors/drivers/sts3215_driver.h"

#include <cmath>
#include <limits>
#include <memory>

#include "absl/status/status.h"
#include "gtest/gtest.h"
#include "robot/action/motors/position_units.h"
#include "robot/action/proto/action_packet.pb.h"
#include "robot/board/interfaces/board_channel.h"

namespace robot::action {
namespace {

class RecordingChannel : public robot::board::BoardChannel {
 public:
  absl::Status Enable() override {
    enable_calls_++;
    return absl::OkStatus();
  }
  absl::Status EnableAtPresentPosition(float, float, uint32_t move_speed) override {
    hold_speed_ = move_speed;
    return absl::OkStatus();
  }
  absl::Status Disable() override {
    disable_calls_++;
    return absl::OkStatus();
  }
  absl::Status SetTarget(robot::board::TargetMode mode, float value) override {
    last_mode_ = mode;
    last_value_ = value;
    set_target_calls_++;
    return set_target_status_;
  }
  absl::StatusOr<robot::board::ChannelFeedback> ReadFeedback() override {
    return feedback;
  }

  robot::board::ChannelFeedback feedback;
  int enable_calls_ = 0;
  uint32_t hold_speed_ = 0;
  int disable_calls_ = 0;
  int set_target_calls_ = 0;
  robot::board::TargetMode last_mode_ = robot::board::TargetMode::kPosition;
  float last_value_ = 0.0f;
  absl::Status set_target_status_ = absl::OkStatus();
};

robot::action::Actuator MakeServoActuator() {
  robot::action::Actuator actuator;
  actuator.set_actuator_name("servo_1");
  actuator.set_id(1);
  actuator.set_motor_type(robot::action::MotorType::MOTOR_STS3215);
  actuator.set_board_name("arm_bus");
  actuator.set_channel(1);
  actuator.set_physical_lower_limit(0.0f);
  actuator.set_physical_upper_limit(4095.0f);
  actuator.set_operational_lower_limit(973.0f);
  actuator.set_operational_upper_limit(3034.0f);
  auto* sts_config = actuator.mutable_sts3215_config();
  sts_config->set_servo_id(1);
  sts_config->set_move_speed(3000);
  // Deliberately just outside the operational range, matching a real so100
  // preset (servo_2's idle_position sits below its operational_lower_limit)
  // to exercise SetIdlePosition's bypass of the operational-limit check.
  sts_config->set_idle_position(950.0f);
  return actuator;
}

TEST(Sts3215DriverTest, MeasuredEnableAndFeedbackUseTheSamePositionScale) {
  auto channel = std::make_shared<RecordingChannel>();
  Sts3215Driver driver(channel, MakeServoActuator());
  ASSERT_TRUE(driver.Init().ok());
  ASSERT_TRUE(driver.EnableAtPresentPosition().ok());
  EXPECT_EQ(channel->hold_speed_, 3000);
  EXPECT_EQ(channel->enable_calls_, 0);
  channel->feedback.position = 2048;
  EXPECT_DOUBLE_EQ(driver.ReadPositionRadians().value(), 3.141592653589793);
  channel->feedback.fault_flags = 1;
  EXPECT_FALSE(driver.ReadPositionRadians().ok());
  channel->feedback.fault_flags = 0;
  channel->feedback.position = 4096;
  EXPECT_FALSE(driver.ReadPositionRadians().ok());
  channel->feedback.position = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(driver.ReadPositionRadians().ok());
}

TEST(Sts3215DriverTest, InitRejectsNullChannel) {
  Sts3215Driver driver(nullptr, MakeServoActuator());

  EXPECT_EQ(driver.Init().code(), absl::StatusCode::kInvalidArgument);
}

TEST(Sts3215DriverTest, InitSeedsChannelWithConfiguredDefaultSpeed) {
  auto channel = std::make_shared<RecordingChannel>();
  Sts3215Driver driver(channel, MakeServoActuator());

  ASSERT_TRUE(driver.Init().ok());

  EXPECT_EQ(channel->set_target_calls_, 1);
  EXPECT_EQ(channel->last_mode_, robot::board::TargetMode::kVelocity);
  EXPECT_FLOAT_EQ(channel->last_value_, 3000.0f);
}

TEST(Sts3215DriverTest, InitAcceptsDisabledChannelWithoutEnablingTorque) {
  auto channel = std::make_shared<RecordingChannel>();
  channel->set_target_status_ = absl::FailedPreconditionError("channel is disabled");
  Sts3215Driver driver(channel, MakeServoActuator());

  ASSERT_TRUE(driver.Init().ok());
  EXPECT_EQ(channel->set_target_calls_, 1);
  EXPECT_EQ(channel->enable_calls_, 0);
  EXPECT_EQ(channel->disable_calls_, 0);
  EXPECT_EQ(driver.SetSpeed(2000.0f).code(), absl::StatusCode::kFailedPrecondition);
}

TEST(Sts3215DriverTest, SetCommandsValidateInputs) {
  auto channel = std::make_shared<RecordingChannel>();
  Sts3215Driver driver(channel, MakeServoActuator());
  ASSERT_TRUE(driver.Init().ok());

  EXPECT_EQ(driver.SetSpeed(-1.0f).code(), absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(driver.SetTorque(-1.0f).code(), absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(driver.SetPosition(100.0f).code(), absl::StatusCode::kInvalidArgument);
  // Only the Init() speed-seed reached the channel; rejected commands did not.
  EXPECT_EQ(channel->set_target_calls_, 1);
}

TEST(Sts3215DriverTest, SetPositionPassesRawTicksThrough) {
  auto channel = std::make_shared<RecordingChannel>();
  Sts3215Driver driver(channel, MakeServoActuator());
  ASSERT_TRUE(driver.Init().ok());

  ASSERT_TRUE(driver.SetPosition(2070.0f).ok());

  EXPECT_EQ(channel->last_mode_, robot::board::TargetMode::kPosition);
  // STS3215 presets express limits in native ticks, so the driver does no
  // unit conversion.
  EXPECT_FLOAT_EQ(channel->last_value_, 2070.0f);
}

TEST(Sts3215DriverTest, SetTorquePositiveEnablesChannel) {
  auto channel = std::make_shared<RecordingChannel>();
  Sts3215Driver driver(channel, MakeServoActuator());
  ASSERT_TRUE(driver.Init().ok());

  ASSERT_TRUE(driver.SetTorque(1.0f).ok());

  EXPECT_EQ(channel->enable_calls_, 1);
  EXPECT_EQ(channel->disable_calls_, 0);
}

TEST(Sts3215DriverTest, HoldEnableUsesConfiguredSpeedAfterRuntimeSpeedChanges) {
  auto channel = std::make_shared<RecordingChannel>();
  auto actuator = MakeServoActuator();
  actuator.mutable_sts3215_config()->set_hold_position_on_enable(true);
  Sts3215Driver driver(channel, actuator);
  ASSERT_TRUE(driver.Init().ok());
  ASSERT_TRUE(driver.SetTorque(1).ok());
  ASSERT_TRUE(driver.SetSpeed(0).ok());
  ASSERT_TRUE(driver.SetTorque(0).ok());
  channel->hold_speed_ = 0;
  ASSERT_TRUE(driver.SetTorque(1).ok());
  EXPECT_EQ(channel->hold_speed_, actuator.sts3215_config().move_speed());
  EXPECT_EQ(channel->enable_calls_, 0);
}

TEST(Sts3215DriverTest, SetTorqueZeroDisablesChannel) {
  auto channel = std::make_shared<RecordingChannel>();
  Sts3215Driver driver(channel, MakeServoActuator());
  ASSERT_TRUE(driver.Init().ok());

  ASSERT_TRUE(driver.SetTorque(0.0f).ok());

  EXPECT_EQ(channel->disable_calls_, 1);
  EXPECT_EQ(channel->enable_calls_, 0);
}

TEST(Sts3215DriverTest, RejectsInvalidIdlePositionsBeforeAnyTargetWrite) {
  auto channel = std::make_shared<RecordingChannel>();
  auto actuator = MakeServoActuator();
  for (float idle : {-1.0f,
                     4096.0f,
                     std::numeric_limits<float>::quiet_NaN(),
                     std::numeric_limits<float>::infinity()}) {
    actuator.mutable_sts3215_config()->set_idle_position(idle);
    Sts3215Driver driver(channel, actuator);
    EXPECT_FALSE(driver.Init().ok());
    EXPECT_FALSE(driver.SetIdlePosition().ok());
    EXPECT_EQ(channel->set_target_calls_, 0);
  }
}

TEST(Sts3215DriverTest, SetIdlePositionBypassesOperationalLimits) {
  auto channel = std::make_shared<RecordingChannel>();
  Sts3215Driver driver(channel, MakeServoActuator());
  ASSERT_TRUE(driver.Init().ok());

  auto status = driver.SetIdlePosition();

  ASSERT_TRUE(status.ok()) << status;
  EXPECT_EQ(channel->last_mode_, robot::board::TargetMode::kPosition);
  EXPECT_FLOAT_EQ(channel->last_value_, 950.0f);
}

TEST(Sts3215DriverTest, SetActionSurfacesChannelFailure) {
  auto channel = std::make_shared<RecordingChannel>();
  channel->set_target_status_ = absl::Status(absl::StatusCode::kUnavailable, "no ack");
  Sts3215Driver driver(channel, MakeServoActuator());
  ASSERT_TRUE(driver.Init().ok());

  robot::action::ActionPacket packet;
  packet.mutable_joint()->set_joint_name("servo_1");
  packet.mutable_joint()->set_position(2070.0f);

  EXPECT_EQ(driver.SetAction(packet).code(), absl::StatusCode::kUnavailable);
}

TEST(Sts3215DriverTest, AcceptsExactPositionEndpointsAndRejectsAdjacentOutsideValues) {
  auto channel = std::make_shared<RecordingChannel>();
  auto actuator = MakeServoActuator();
  actuator.set_operational_lower_limit(504);
  actuator.set_operational_upper_limit(895);
  Sts3215Driver driver(channel, actuator);
  ASSERT_TRUE(driver.Init().ok());
  ActionPacket packet;
  auto* command = packet.mutable_joint();
  command->set_joint_name(actuator.actuator_name());
  for (auto encoding : {JointCommand::POSITION_SI, JointCommand::POSITION_NATIVE}) {
    command->set_position_encoding(encoding);
    for (double ticks : {504.0, 895.0}) {
      const double endpoint =
          encoding == JointCommand::POSITION_SI ? kSts3215Ticks.ToRadians(ticks) : ticks;
      command->set_position(endpoint);
      ASSERT_TRUE(driver.SetAction(packet).ok()) << encoding << " " << ticks;
      EXPECT_EQ(channel->last_value_, ticks);
      const int writes = channel->set_target_calls_;
      command->set_position(std::nextafter(endpoint, ticks == 504 ? 0.0 : 1000.0));
      EXPECT_EQ(driver.SetAction(packet).code(), absl::StatusCode::kInvalidArgument);
      EXPECT_EQ(channel->set_target_calls_, writes);
    }
  }
}

TEST(Sts3215DriverTest, JointCommandConvertsPositionAndRejectsUnsupportedFieldsBeforeWrites) {
  auto channel = std::make_shared<RecordingChannel>();
  Sts3215Driver driver(channel, MakeServoActuator());
  ASSERT_TRUE(driver.Init().ok());
  ActionPacket packet;
  auto* command = packet.mutable_joint();
  command->set_units(robot::action::JointCommand::SI);
  command->set_position_encoding(JointCommand::POSITION_SI);
  command->set_joint_name("servo_1");
  command->set_position(3.14159265358979323846);
  command->set_frame_id("base");
  packet.set_timestamp(123.25);
  ASSERT_TRUE(driver.SetAction(packet).ok());
  EXPECT_EQ(channel->last_mode_, robot::board::TargetMode::kPosition);
  EXPECT_NEAR(channel->last_value_, 2048.0f, 0.001f);
  const int writes = channel->set_target_calls_;
  const int enables = channel->enable_calls_;
  const int disables = channel->disable_calls_;
  for (double value : {0.0, -1.0, 1.0}) {
    command->set_velocity(value);
    EXPECT_EQ(driver.SetAction(packet).code(), absl::StatusCode::kUnimplemented);
    command->clear_velocity();
    command->set_effort(value);
    EXPECT_EQ(driver.SetAction(packet).code(), absl::StatusCode::kUnimplemented);
    command->clear_effort();
  }
  command->set_position_encoding(JointCommand::POSITION_NORMALIZED_MINUS_ONE_ONE);
  EXPECT_FALSE(driver.SetAction(packet).ok());
  command->set_position_encoding(JointCommand::POSITION_SI);
  command->set_joint_name("wrong_joint");
  EXPECT_FALSE(driver.SetAction(packet).ok());
  command->set_joint_name("servo_1");
  for (double value : {std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity(),
                       std::numeric_limits<double>::max(),
                       std::numeric_limits<double>::denorm_min(),
                       1000.0}) {
    command->set_position(value);
    EXPECT_FALSE(driver.SetAction(packet).ok());
  }
  command->clear_position();
  EXPECT_FALSE(driver.SetAction(packet).ok());
  command->set_velocity(0);
  command->set_effort(0);
  EXPECT_FALSE(driver.SetAction(packet).ok());
  EXPECT_EQ(channel->set_target_calls_, writes);
  EXPECT_EQ(channel->enable_calls_, enables);
  EXPECT_EQ(channel->disable_calls_, disables);
}

TEST(Sts3215DriverTest, NativeJointValidatesAllFieldsBeforeWriting) {
  auto channel = std::make_shared<RecordingChannel>();
  Sts3215Driver driver(channel, MakeServoActuator());
  ASSERT_TRUE(driver.Init().ok());
  ActionPacket packet;
  auto* joint = packet.mutable_joint();
  joint->set_joint_name("servo_1");
  joint->set_position(2048);
  joint->set_velocity(20);
  ASSERT_TRUE(driver.SetAction(packet).ok());
  const int writes = channel->set_target_calls_;
  joint->set_position(1e9);
  EXPECT_FALSE(driver.SetAction(packet).ok());
  EXPECT_EQ(channel->set_target_calls_, writes);
  joint->clear_position();
  ASSERT_TRUE(driver.SetAction(packet).ok());
  joint->set_velocity(-1);
  EXPECT_FALSE(driver.SetAction(packet).ok());
}

}  // namespace
}  // namespace robot::action
