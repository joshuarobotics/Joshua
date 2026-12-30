#include "robot/action/motors/motor_capabilities.h"

#include <cmath>
#include <limits>
#include <string>

#include "gtest/gtest.h"

namespace robot::action {
namespace {

class MotorCapabilitiesTest : public testing::Test {
 protected:
  void SetUp() override {
    action.set_action_type(ACTUATOR);
    joint.set_actuator_name("wrist");
    joint.set_motor_type(MOTOR_STS3215);
    joint.set_board_name("bus");
    joint.set_channel(2);
    joint.set_operational_lower_limit(1024);
    joint.set_operational_upper_limit(2048);
    joint.mutable_sts3215_config()->set_idle_position(847);
    auto* bus = boards.Add();
    bus->set_name("bus");
    bus->set_board_type(board::FEETECH_BUS);
    auto* channel = bus->add_channels();
    channel->set_index(2);
    channel->set_drive(board::SERVO_BUS_UART);
    channel->mutable_servo_bus()->set_servo_id(7);
  }

  absl::StatusOr<JointCapabilities> Resolve() const {
    return ResolveMotorCapabilities(joint, boards[0].board_type(), boards[0].channels(0));
  }

  SingleAction action;
  Actuator& joint = *action.mutable_actuator();
  google::protobuf::RepeatedPtrField<board::Board> boards;
};

TEST_F(MotorCapabilitiesTest, ResolvesRevolutePositionInRadiansWithoutChangingNativeSettings) {
  const auto result = Resolve();
  ASSERT_TRUE(result.ok()) << result.status();
  EXPECT_EQ(result->joint_type, ::config::KinematicLink::REVOLUTE);
  EXPECT_EQ(result->command, JointInterface::kPositionRadians);
  EXPECT_EQ(result->state, JointInterface::kPositionRadians);
  EXPECT_DOUBLE_EQ(result->position_limits.lower_rad, std::acos(-1.0) / 2);
  EXPECT_DOUBLE_EQ(result->position_limits.upper_rad, std::acos(-1.0));
  EXPECT_EQ(joint.operational_lower_limit(), 1024);
  EXPECT_EQ(joint.sts3215_config().idle_position(), 847);
  EXPECT_EQ(joint.sts3215_config().servo_id(), 0u);
}

TEST_F(MotorCapabilitiesTest, CompatibleDriveAloneDoesNotEnableCoordinatedControl) {
  boards[0].mutable_channels(0)->set_drive(board::STEP_DIR);
  EXPECT_EQ(Resolve().status().code(), absl::StatusCode::kInvalidArgument);
  joint.set_motor_type(MOTOR_STEPPER_NEMA17);
  joint.mutable_stepper_config();
  const auto result = Resolve();
  EXPECT_EQ(result.status().code(), absl::StatusCode::kInvalidArgument);
  EXPECT_NE(result.status().message().find("Unsupported joint control motor"), std::string::npos);
  EXPECT_TRUE(ValidateSingleActionMotor(action, boards).ok());
}

TEST_F(MotorCapabilitiesTest, HoldRequiresMatchingFeetechServoAndPositiveBoundedSpeed) {
  auto* sts = joint.mutable_sts3215_config();
  sts->set_move_speed(0);
  EXPECT_FALSE(Resolve()->can_enable_at_present_position);
  sts->set_move_speed(100);
  EXPECT_TRUE(Resolve()->can_enable_at_present_position);
  sts->set_hold_position_on_enable(true);
  sts->set_servo_id(7);
  for (auto speed : {0, 1, 32767, 32768}) {
    sts->set_move_speed(speed);
    const bool valid = speed == 1 || speed == 32767;
    EXPECT_EQ(Resolve().ok(), valid) << speed;
    EXPECT_EQ(ValidateSingleActionMotor(action, boards).ok(), valid) << speed;
  }
  sts->set_move_speed(1);
  sts->set_servo_id(8);
  EXPECT_FALSE(Resolve().ok());
  EXPECT_FALSE(ValidateSingleActionMotor(action, boards).ok());
  sts->set_servo_id(7);
  boards[0].set_board_type(board::MOCK);
  EXPECT_FALSE(Resolve().ok());
  EXPECT_FALSE(ValidateSingleActionMotor(action, boards).ok());
}

TEST_F(MotorCapabilitiesTest, LegacyAndCoordinatedMotorsShareCalibrationButDifferOnWholeTicks) {
  joint.set_operational_lower_limit(1024.5);
  auto* sts = joint.mutable_sts3215_config();
  sts->set_hold_position_on_enable(true);
  sts->set_move_speed(1);
  EXPECT_TRUE(ValidateSingleActionMotor(action, boards).ok());
  EXPECT_FALSE(Resolve().ok());
  joint.set_operational_lower_limit(1024);
  sts->set_idle_position(std::numeric_limits<float>::quiet_NaN());
  EXPECT_FALSE(ValidateSingleActionMotor(action, boards).ok());
  EXPECT_FALSE(Resolve().ok());
  joint.clear_sts3215_config();
  EXPECT_TRUE(ValidateSingleActionMotor(action, boards).ok());
  EXPECT_FALSE(Resolve().ok());
}

TEST_F(MotorCapabilitiesTest, LegacyHoldRejectsMismatchedMotorEvenWithValidStsSettings) {
  joint.mutable_sts3215_config()->set_hold_position_on_enable(true);
  joint.mutable_sts3215_config()->set_move_speed(1);
  joint.set_motor_type(MOTOR_STEPPER_NEMA17);
  EXPECT_FALSE(ValidateSingleActionMotor(action, boards).ok());
}

}  // namespace
}  // namespace robot::action
