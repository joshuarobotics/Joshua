#include "robot/action/factory/action_factory.h"

#include "absl/status/status.h"
#include "config/proto/robot.pb.h"
#include "google/protobuf/repeated_ptr_field.h"
#include "gtest/gtest.h"
#include "robot/action/motors/position_units.h"
#include "robot/board/feetech_bus/feetech_test_utils.h"
#include "robot/comm/factory/comm_factory.h"

namespace robot::action {
namespace {

// Board-layer single action: MOTOR_STEPPER_NEMA17 bound to a MOCK board's
// STEP_DIR channel, so the resolution flow runs without hardware.
robot::action::SingleAction MakeBoardJointSingleAction() {
  robot::action::SingleAction single_action;
  single_action.set_action_type(robot::action::ActionType::ACTUATOR);

  auto* actuator = single_action.mutable_actuator();
  actuator->set_actuator_name("joint_1");
  actuator->set_id(1);
  actuator->set_motor_type(robot::action::MotorType::MOTOR_STEPPER_NEMA17);
  actuator->set_board_name("mock_board_1");
  actuator->set_channel(0);
  actuator->mutable_stepper_config()->set_steps_per_degree(1);
  actuator->mutable_stepper_config()->set_gear_ratio(1);
  actuator->set_operational_lower_limit(-90.0f);
  actuator->set_operational_upper_limit(90.0f);
  return single_action;
}

config::Robot MakeRobotWithMockBoard() {
  config::Robot robot_config;
  auto* board = robot_config.add_boards();
  board->set_name("mock_board_1");
  board->set_board_type(robot::board::BoardType::MOCK);
  auto* channel = board->add_channels();
  channel->set_index(0);
  channel->set_drive(robot::board::DriveInterface::STEP_DIR);
  return robot_config;
}

class ActionFactoryBoardPathTest : public ::testing::Test {
 protected:
  void TearDown() override {
    robot::board::BoardFactory::ResetForTesting();
    robot::comm::CommFactory::SetCommTransportFactoryForTesting(nullptr);
  }
};

// Board-layer single action: MOTOR_STS3215 bound to a MOCK board's
// SERVO_BUS_UART channel, so the resolution flow runs without hardware
// (robot/board/AGENTS.md — MOTOR_STS3215 now resolves through
// BoardFactory like every other motor, no more transitional comm bridge).
robot::action::SingleAction MakeBoardServoSingleAction() {
  robot::action::SingleAction single_action;
  single_action.set_action_type(robot::action::ActionType::ACTUATOR);

  auto* actuator = single_action.mutable_actuator();
  actuator->set_actuator_name("servo_1");
  actuator->set_id(1);
  actuator->set_motor_type(robot::action::MotorType::MOTOR_STS3215);
  actuator->set_board_name("mock_bus_1");
  actuator->set_channel(0);
  actuator->set_operational_lower_limit(0.0f);
  actuator->set_operational_upper_limit(4095.0f);
  actuator->mutable_sts3215_config()->set_servo_id(1);
  return single_action;
}

config::Robot MakeRobotWithMockServoBoard() {
  config::Robot robot_config;
  auto* board = robot_config.add_boards();
  board->set_name("mock_bus_1");
  board->set_board_type(robot::board::BoardType::MOCK);
  auto* channel = board->add_channels();
  channel->set_index(0);
  channel->set_drive(robot::board::DriveInterface::SERVO_BUS_UART);
  return robot_config;
}

TEST_F(ActionFactoryBoardPathTest, CreatesSts3215DriverOverMockBoardChannel) {
  auto robot_config = MakeRobotWithMockServoBoard();

  auto action_or = robot::action::ActionFactory::CreateAction(MakeBoardServoSingleAction(),
                                                              robot_config.boards());

  ASSERT_TRUE(action_or.ok()) << action_or.status();
  EXPECT_EQ((*action_or)->GetId(), "sts3215_driver_servo_1");
}

TEST_F(ActionFactoryBoardPathTest, ExclusiveServoChainSharesTransportAndRetiresOnWriteFault) {
  auto wire = std::make_shared<board::FakeFeetechBus>();
  int opens = 0;
  comm::CommFactory::SetCommTransportFactoryForTesting(
      [&](const auto&) -> absl::StatusOr<comm::CommTransport> {
        ++opens;
        return comm::CommTransport{std::static_pointer_cast<comm::MessageTransport>(wire)};
      });
  auto config = MakeRobotWithMockServoBoard().boards(0);
  config.set_board_type(board::FEETECH_BUS);
  config.mutable_comm()->set_comm_type(comm::SERIAL);
  config.mutable_comm()->set_transport_type(comm::MESSAGE);
  auto* serial = config.mutable_comm()->mutable_serial_config();
  serial->set_port("/offline/feetech");
  serial->set_baudrate(1000000);
  serial->set_message_adapter(comm::CALLER_SIZED);
  config.mutable_channels(0)->mutable_servo_bus()->set_servo_id(1);
  auto* second = config.add_channels();
  second->set_index(1);
  second->set_drive(board::SERVO_BUS_UART);
  second->mutable_servo_bus()->set_servo_id(2);
  wire->Identify(1);
  EXPECT_FALSE(board::BoardFactory::OpenExclusive(config).ok());
  EXPECT_EQ(wire.use_count(), 1);
  wire->Identify(1);
  wire->Identify(2);
  auto bus = board::BoardFactory::OpenExclusive(config);
  ASSERT_TRUE(bus.ok()) << bus.status();
  auto alias = config;
  alias.set_name("another");
  alias.mutable_comm()->mutable_serial_config()->set_port("/offline/./feetech");
  EXPECT_FALSE(board::BoardFactory::GetOrCreate(alias).ok());
  EXPECT_EQ(opens, 2);
  auto a = MakeBoardServoSingleAction().actuator();
  a.mutable_sts3215_config()->set_move_speed(100);
  auto b = a;
  b.set_actuator_name("servo_2");
  b.set_channel(1);
  b.mutable_sts3215_config()->set_servo_id(2);
  auto first = ActionFactory::CreateMotor(a, **bus);
  auto next = ActionFactory::CreateMotor(b, **bus);
  ASSERT_TRUE(first.ok());
  ASSERT_TRUE(next.ok());
  wire->Hold(1, 1024, 100);
  wire->Hold(2, 2048, 100);
  ASSERT_TRUE((*first)->EnableAtPresentPosition().ok());
  ASSERT_TRUE((*next)->EnableAtPresentPosition().ok());
  wire->Reply(2, {0, 8});
  EXPECT_EQ((*next)->ReadPositionRadians().value(), kSts3215Ticks.ToRadians(2048));
  const auto count = wire->written_.size();
  EXPECT_FALSE((*first)->SetPosition(4096).ok());
  EXPECT_EQ(wire->written_.size(), count);
  wire->Reply(1);
  ASSERT_TRUE((*first)->SetPosition(1234).ok());
  EXPECT_FALSE((*next)->SetPosition(456).ok());
  EXPECT_FALSE((*first)->SetPosition(567).ok());
  EXPECT_EQ(wire->written_.size(), count + 2);
  EXPECT_FALSE((*first)->SetTorque(0).ok());
  EXPECT_FALSE((*next)->SetTorque(0).ok());
  EXPECT_EQ(wire->write_calls_, 2);
  first->reset();
  next->reset();
  EXPECT_TRUE(board::BoardFactory::ReleaseExclusive(*bus).ok());
  EXPECT_EQ(wire.use_count(), 1);
  EXPECT_EQ(opens, 2);
}

// Board-layer single action: MOTOR_STEPPER_NEMA17 bound to a MOCK board's
// STEP_DIR channel, so the resolution flow runs without hardware
// (robot/board/AGENTS.md).
robot::action::SingleAction MakeBoardStepperSingleAction() {
  robot::action::SingleAction single_action;
  single_action.set_action_type(robot::action::ActionType::ACTUATOR);

  auto* actuator = single_action.mutable_actuator();
  actuator->set_actuator_name("stepper_1");
  actuator->set_id(1);
  actuator->set_motor_type(robot::action::MotorType::MOTOR_STEPPER_NEMA17);
  actuator->set_board_name("mock_stepper_1");
  actuator->set_channel(0);
  actuator->set_operational_lower_limit(-90.0f);
  actuator->set_operational_upper_limit(90.0f);
  actuator->mutable_stepper_config()->set_steps_per_degree(200.0f * 16.0f / 360.0f);
  actuator->mutable_stepper_config()->set_gear_ratio(1.0f);
  return single_action;
}

config::Robot MakeRobotWithMockStepperBoard() {
  config::Robot robot_config;
  auto* board = robot_config.add_boards();
  board->set_name("mock_stepper_1");
  board->set_board_type(robot::board::BoardType::MOCK);
  auto* channel = board->add_channels();
  channel->set_index(0);
  channel->set_drive(robot::board::DriveInterface::STEP_DIR);
  return robot_config;
}

TEST_F(ActionFactoryBoardPathTest, CreatesStepperDriverOverMockBoardChannel) {
  auto robot_config = MakeRobotWithMockStepperBoard();

  auto action_or = robot::action::ActionFactory::CreateAction(MakeBoardStepperSingleAction(),
                                                              robot_config.boards());

  ASSERT_TRUE(action_or.ok()) << action_or.status();
  EXPECT_EQ((*action_or)->GetId(), "stepper_driver_stepper_1");
}

TEST_F(ActionFactoryBoardPathTest, RejectsActuatorWithoutMotorType) {
  auto robot_config = MakeRobotWithMockBoard();
  auto single_action = MakeBoardJointSingleAction();
  single_action.mutable_actuator()->set_motor_type(robot::action::MotorType::MOTOR_INVALID);

  auto action_or = robot::action::ActionFactory::CreateAction(single_action, robot_config.boards());

  EXPECT_EQ(action_or.status().code(), absl::StatusCode::kInvalidArgument);
}

TEST_F(ActionFactoryBoardPathTest, ReportsUnknownBoardName) {
  auto robot_config = MakeRobotWithMockBoard();
  auto single_action = MakeBoardJointSingleAction();
  single_action.mutable_actuator()->set_board_name("no_such_board");

  auto action_or = robot::action::ActionFactory::CreateAction(single_action, robot_config.boards());

  EXPECT_EQ(action_or.status().code(), absl::StatusCode::kNotFound);
}

TEST_F(ActionFactoryBoardPathTest, ReportsUndeclaredChannel) {
  auto robot_config = MakeRobotWithMockBoard();
  auto single_action = MakeBoardJointSingleAction();
  single_action.mutable_actuator()->set_channel(5);

  auto action_or = robot::action::ActionFactory::CreateAction(single_action, robot_config.boards());

  EXPECT_EQ(action_or.status().code(), absl::StatusCode::kNotFound);
}

TEST_F(ActionFactoryBoardPathTest, RejectsMotorOnIncompatibleDrive) {
  auto robot_config = MakeRobotWithMockBoard();
  robot_config.mutable_boards(0)->mutable_channels(0)->set_drive(
      robot::board::DriveInterface::SERVO_BUS_UART);

  auto action_or = robot::action::ActionFactory::CreateAction(MakeBoardJointSingleAction(),
                                                              robot_config.boards());

  EXPECT_EQ(action_or.status().code(), absl::StatusCode::kInvalidArgument);
}

TEST(ActionFactoryTest, RetiredTiDemoIsRejectedBeforeBoardResolution) {
  auto action = MakeBoardJointSingleAction();
  action.mutable_actuator()->set_motor_type(MOTOR_TI_DEMO);
  auto result = ActionFactory::CreateAction(action, {});
  EXPECT_EQ(result.status().code(), absl::StatusCode::kInvalidArgument);
  EXPECT_NE(result.status().message().find("retired"), std::string::npos);
  action = MakeBoardJointSingleAction();
  action.mutable_actuator()->mutable_am243_ethercat_config();
  result = ActionFactory::CreateAction(action, {});
  EXPECT_EQ(result.status().code(), absl::StatusCode::kInvalidArgument);
  EXPECT_NE(result.status().message().find("retired"), std::string::npos);
}

TEST(ActionFactoryTest, RejectsDeprecatedActuatorType) {
  robot::action::SingleAction single_action;
  single_action.set_action_type(robot::action::ActionType::ACTUATOR);
  auto* actuator = single_action.mutable_actuator();
  actuator->set_actuator_name("legacy_joint_1");
  actuator->set_actuator_type(robot::action::ActuatorType::AM243_ETHERCAT_ACTUATOR);
  actuator->set_motor_type(robot::action::MotorType::MOTOR_TI_DEMO);
  actuator->set_board_name("am243_1");
  actuator->set_channel(0);

  auto action_or = robot::action::ActionFactory::CreateAction(
      single_action, google::protobuf::RepeatedPtrField<robot::board::Board>{});

  EXPECT_EQ(action_or.status().code(), absl::StatusCode::kInvalidArgument);
  EXPECT_NE(action_or.status().message().find("deprecated actuator_type"), std::string::npos);
}

}  // namespace
}  // namespace robot::action
