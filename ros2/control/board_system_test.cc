#include "ros2/control/board_system.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <future>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "config/config_utils.h"
#include "google/protobuf/text_format.h"
#include "gtest/gtest.h"
#include "hardware_interface/component_parser.hpp"
#include "robot/action/motors/position_units.h"
#include "robot/board/feetech_bus/feetech_protocol.h"
#include "robot/board/feetech_bus/feetech_test_utils.h"
#include "robot/comm/factory/comm_factory.h"
#include "ros2/control/mapping.h"

namespace ros2_control_adapter {
namespace {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using robot::action::kSts3215Ticks;
namespace ft = robot::board::feetech;

class BoardSystemTest : public testing::Test {
 protected:
  void SetUp() override {
    ASSERT_EQ(setenv("JOSHUA_CONTROL_CONFIG", path.c_str(), 1), 0);
    const auto parsed = config::config_util::LoadConfig("ros2/control/testdata/arm.pbtxt");
    ASSERT_TRUE(parsed.ok());
    config = *parsed;
    std::ifstream file("ros2/control/testdata/arm.urdf");
    model.assign(std::istreambuf_iterator<char>(file), {});
    robot::comm::CommFactory::SetCommTransportFactoryForTesting(
        [this](const auto&) -> absl::StatusOr<robot::comm::CommTransport> {
          ++opens;
          return robot::comm::CommTransport{
              std::static_pointer_cast<robot::comm::MessageTransport>(wire)};
        });
  }

  void TearDown() override {
    system.on_shutdown(state);
    robot::comm::CommFactory::SetCommTransportFactoryForTesting(nullptr);
    unsetenv("JOSHUA_CONTROL_CONFIG");
  }

  void UseFeetech() {
    auto& board = *config.mutable_robot()->mutable_boards(0);
    board.set_board_type(robot::board::FEETECH_BUS);
    auto* comm = board.mutable_comm();
    comm->set_comm_type(robot::comm::SERIAL);
    comm->set_transport_type(robot::comm::MESSAGE);
    auto* serial = comm->mutable_serial_config();
    serial->set_port("/offline/arm");
    serial->set_baudrate(1000000);
    serial->set_message_adapter(robot::comm::CALLER_SIZED);
    for (auto& channel : *board.mutable_channels())
      channel.mutable_servo_bus()->set_servo_id(channel.index() + 10);
    for (auto& joint : *config.mutable_robot()->mutable_joint_control()->mutable_joints())
      joint.mutable_sts3215_config()->set_hold_position_on_enable(true);
  }

  void Prepare() {
    std::string text;
    ASSERT_TRUE(google::protobuf::TextFormat::PrintToString(config, &text));
    std::ofstream(path) << text;
    const auto output = MapJointControl(config, model);
    ASSERT_TRUE(output.ok()) << output.status();
    params.hardware_info =
        hardware_interface::parse_control_resources_from_urdf(output->urdf).at(0);
    params.clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  }

  void Initialize() {
    ASSERT_NO_FATAL_FAILURE(Prepare());
    ASSERT_EQ(system.init(params), CallbackReturn::SUCCESS);
    states = system.on_export_state_interfaces();
    commands = system.on_export_command_interfaces();
    ASSERT_EQ(states.size(), 2u);
    ASSERT_EQ(commands.size(), 2u);
    ASSERT_EQ(states[0]->get_name(), "wrist/position");
    ASSERT_EQ(commands[0]->get_name(), "wrist/position");
    ASSERT_EQ(states[1]->get_name(), "elbow/position");
    ASSERT_EQ(commands[1]->get_name(), "elbow/position");
    EXPECT_EQ(opens, 0);
  }

  void ConfigureFeetech(uint8_t elbow_return_level = 1) {
    UseFeetech();
    ASSERT_NO_FATAL_FAILURE(Initialize());
    wire->Identify(11, elbow_return_level);
    wire->Identify(12);
    Positions();
    ASSERT_EQ(system.on_configure(state), CallbackReturn::SUCCESS);
    const auto before = wire->written_.size();
    ASSERT_EQ(system.on_activate(state), CallbackReturn::SUCCESS);
    EXPECT_EQ(wire->written_.size(), before);
    EXPECT_EQ(opens, 1);
  }

  void Positions() {
    wire->Reply(12, {0, 4});
    wire->Reply(11, {0, 3});
  }

  static return_type Start(BoardSystem& board, const std::vector<std::string>& keys) {
    const auto result = board.prepare_command_mode_switch(keys, {});
    return result == return_type::OK ? board.perform_command_mode_switch(keys, {}) : result;
  }

  void ActivateMock() {
    ASSERT_NO_FATAL_FAILURE(Initialize());
    ASSERT_EQ(system.on_configure(state), CallbackReturn::SUCCESS);
    ASSERT_EQ(system.on_activate(state), CallbackReturn::SUCCESS);
    ASSERT_EQ(Start(system, claims), return_type::OK);
  }

  void ActivateFeetech(uint8_t elbow_return_level = 1) {
    ASSERT_NO_FATAL_FAILURE(ConfigureFeetech(elbow_return_level));
    wire->Hold(12, 1024, 100);
    wire->Hold(11, 768, 100, elbow_return_level);
    Positions();
    ASSERT_EQ(Start(system, claims), return_type::OK);
  }

  void ConfigureBoardPair(BoardSystem& peer) {
    UseFeetech();
    auto* elbow = config.mutable_robot()->mutable_joint_control()->mutable_joints(1);
    elbow->set_board_name("elbow_bus");
    elbow->mutable_sts3215_config()->clear_hold_position_on_enable();
    auto* mock = config.mutable_robot()->add_boards();
    mock->set_name("elbow_bus");
    mock->set_board_type(robot::board::MOCK);
    auto* channel = mock->add_channels();
    channel->set_index(1);
    channel->set_drive(robot::board::SERVO_BUS_UART);
    ASSERT_NO_FATAL_FAILURE(Prepare());
    ASSERT_EQ(system.init(params), CallbackReturn::SUCCESS);
    system.on_export_state_interfaces();
    commands = system.on_export_command_interfaces();
    wire->Identify(11);
    wire->Identify(12);
    wire->Reply(12, {0, 4});
    ASSERT_EQ(system.on_configure(state), CallbackReturn::SUCCESS);
    ASSERT_EQ(system.on_activate(state), CallbackReturn::SUCCESS);

    params.hardware_info =
        hardware_interface::parse_control_resources_from_urdf(params.hardware_info.original_xml)
            .at(1);
    ASSERT_EQ(peer.init(params), CallbackReturn::SUCCESS);
    peer.on_export_state_interfaces();
    commands.push_back(peer.on_export_command_interfaces().at(0));
    ASSERT_EQ(peer.on_configure(state), CallbackReturn::SUCCESS);
    ASSERT_EQ(peer.on_activate(state), CallbackReturn::SUCCESS);
  }

  const std::vector<std::string> claims{"wrist/position", "elbow/position"};

  void Command(double wrist, double elbow) {
    ASSERT_TRUE(commands[0]->set_value(wrist));
    ASSERT_TRUE(commands[1]->set_value(elbow));
  }

  config::Config config;
  std::string path = testing::TempDir() + "/preset.pbtxt";
  std::string model;
  int opens = 0;
  std::shared_ptr<robot::board::FakeFeetechBus> wire =
      std::make_shared<robot::board::FakeFeetechBus>();
  hardware_interface::HardwareComponentParams params;
  BoardSystem system;
  rclcpp_lifecycle::State state;
  rclcpp::Time time{0};
  rclcpp::Duration period{0, 10000000};
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> states;
  std::vector<hardware_interface::CommandInterface::SharedPtr> commands;
};

TEST_F(BoardSystemTest, JoshuaMockRoundTripsOrderedSiPositionsAcrossLifecycle) {
  ASSERT_NO_FATAL_FAILURE(Initialize());
  ASSERT_EQ(system.on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_DOUBLE_EQ(states[1]->get_optional().value(), kSts3215Ticks.ToRadians(512));
  Command(0.5, 1.25);
  ASSERT_EQ(system.on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(Start(system, claims), return_type::OK);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  EXPECT_DOUBLE_EQ(states[0]->get_optional().value(), 0);
  Command(0.5, 1.25);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  EXPECT_NEAR(states[0]->get_optional().value(), 0.5, 1e-6);
  EXPECT_NEAR(states[1]->get_optional().value(), 1.25, 1e-6);
  Command(0.25, 1.0);
  EXPECT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(system.on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(system.write(time, period), return_type::OK);
  EXPECT_EQ(system.read(time, period), return_type::OK);
  EXPECT_NEAR(states[0]->get_optional().value(), 0.5, 1e-6);
  EXPECT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(system.on_cleanup(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  EXPECT_EQ(system.on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(opens, 0);
}

TEST_F(BoardSystemTest, FrozenRosTimeDoesNotExtendThePhysicalCommandDeadline) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  const rclcpp::Time frozen(0, 0, RCL_ROS_TIME);
  Positions();
  ASSERT_EQ(system.read(frozen, period), return_type::OK);
  const auto before = wire->written_.size();
  Command(0.5, 1.25);
  wire->Reply(11);
  wire->Reply(12);
  std::this_thread::sleep_for(std::chrono::milliseconds(11));
  EXPECT_EQ(system.write(frozen, period), return_type::ERROR);
  ASSERT_EQ(wire->written_.size(), before + 2);
  EXPECT_EQ(wire->written_[before], ft::BuildWritePacket(11, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(system.perform_command_mode_switch(claims, {}), return_type::ERROR);
  EXPECT_EQ(system.on_activate(state), CallbackReturn::ERROR);
  EXPECT_EQ(system.on_error(state), CallbackReturn::SUCCESS);
}

TEST_F(BoardSystemTest, FaultRecoveryRequiresReconfigurationActivationAndNewClaims) {
  ASSERT_NO_FATAL_FAILURE(Initialize());
  ASSERT_EQ(system.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(system.on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(Start(system, claims), return_type::OK);
  Command(0.5, 1.6);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  EXPECT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(system.on_activate(state), CallbackReturn::ERROR);
  EXPECT_EQ(system.on_error(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(system.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(system.on_activate(state), CallbackReturn::SUCCESS);
  Command(0.5, 1.25);
  EXPECT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(Start(system, claims), return_type::OK);
  EXPECT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  EXPECT_DOUBLE_EQ(states[0]->get_optional().value(), 0);
  Command(0.5, 1.25);
  EXPECT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  EXPECT_NEAR(states[1]->get_optional().value(), 1.25, 1e-6);
}

TEST_F(BoardSystemTest, RejectsUntrustedAndMismatchedBindingsBeforeIo) {
  UseFeetech();
  ASSERT_NO_FATAL_FAILURE(Prepare());
  const auto valid = params;
  const auto reject = [&] {
    BoardSystem invalid;
    EXPECT_EQ(invalid.init(params), CallbackReturn::ERROR);
    EXPECT_EQ(invalid.on_configure(state), CallbackReturn::ERROR);
    params = valid;
  };
  unsetenv("JOSHUA_CONTROL_CONFIG");
  reject();
  ASSERT_EQ(setenv("JOSHUA_CONTROL_CONFIG", path.c_str(), 1), 0);
  auto& info = params.hardware_info;
  info.hardware_parameters["board_name"] = "unknown";
  reject();
  info.joints[0].command_interfaces.front().name = "velocity";
  reject();
  info.joints[1].state_interfaces.push_back(info.joints[1].state_interfaces.front());
  reject();
  info.joints[0].parameters["channel"] = "1";
  reject();
  info.joints[0].command_interfaces.front().max = "5";
  reject();
  info.joints[0].state_interfaces.front().initial_value = "0";
  reject();
  std::swap(info.joints[0], info.joints[1]);
  reject();
  info.joints.pop_back();
  reject();
  config.mutable_robot()->mutable_joint_control()->add_vendor_boards("arm_bus");
  std::string text;
  ASSERT_TRUE(google::protobuf::TextFormat::PrintToString(config, &text));
  std::ofstream(path) << text;
  reject();
  EXPECT_EQ(opens, 0);
}

TEST_F(BoardSystemTest, OneFeetechSessionHoldsThenConsumesEachFreshCommandOnce) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  EXPECT_DOUBLE_EQ(states[0]->get_optional().value(), kSts3215Ticks.ToRadians(1024));
  EXPECT_DOUBLE_EQ(states[1]->get_optional().value(), kSts3215Ticks.ToRadians(768));
  const auto start = wire->written_.size();
  Command(kSts3215Ticks.ToRadians(256), kSts3215Ticks.ToRadians(1024));
  wire->Reply(12);
  wire->Reply(11);
  EXPECT_EQ(system.write(time, period), return_type::OK);
  EXPECT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(wire->written_.size(), start + 2);
  EXPECT_EQ(wire->written_[start],
            ft::BuildWritePacket(12, ft::kRegGoalPosition, {0, 1, 0, 0, 100, 0}));
  EXPECT_EQ(wire->written_[start + 1],
            ft::BuildWritePacket(11, ft::kRegGoalPosition, {0, 4, 0, 0, 100, 0}));
  wire->Reply(12, {0, 1});
  wire->Reply(11, {0, 4});
  EXPECT_EQ(system.read(time, period), return_type::OK);
  EXPECT_DOUBLE_EQ(states[0]->get_optional().value(), kSts3215Ticks.ToRadians(256));
  wire->Reply(11);
  wire->Reply(12);
  EXPECT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(system.on_cleanup(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(opens, 1);
  EXPECT_EQ(wire.use_count(), 1);
}

TEST_F(BoardSystemTest, HoldBudgetIsCheckedAtGenerationAndBeforeOpeningTheBus) {
  UseFeetech();
  for (auto& joint : *config.mutable_robot()->mutable_joint_control()->mutable_joints())
    joint.mutable_sts3215_config()->clear_hold_position_on_enable();
  auto* policy = config.mutable_robot()
                     ->mutable_boards(0)
                     ->mutable_comm()
                     ->mutable_serial_config()
                     ->mutable_io_policy();
  policy->set_max_transfer_bytes(20);
  ASSERT_NO_FATAL_FAILURE(Prepare());
  policy->set_max_transfer_bytes(19);
  EXPECT_FALSE(MapJointControl(config, model).ok());
  std::string text;
  ASSERT_TRUE(google::protobuf::TextFormat::PrintToString(config, &text));
  std::ofstream(path) << text;
  EXPECT_EQ(system.init(params), CallbackReturn::ERROR);
  EXPECT_EQ(opens, 0);
}

TEST_F(BoardSystemTest, FailureIdentifyingSecondServoReleasesBusForExplicitRetry) {
  UseFeetech();
  ASSERT_NO_FATAL_FAILURE(Initialize());
  wire->Identify(11);
  EXPECT_EQ(system.on_configure(state), CallbackReturn::FAILURE);
  EXPECT_EQ(wire.use_count(), 1);
  wire->Identify(11);
  wire->Identify(12);
  Positions();
  ASSERT_EQ(system.on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(opens, 2);
}

TEST_F(BoardSystemTest, IncompleteOwnershipCannotEnableTorqueOrReplayTargets) {
  ASSERT_NO_FATAL_FAILURE(ConfigureFeetech());
  const auto before = wire->written_.size();
  ASSERT_EQ(Start(system, {"wrist/position"}), return_type::OK);
  Command(0.2, 1.3);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  EXPECT_EQ(wire->written_.size(), before);
  ASSERT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(system.perform_command_mode_switch(claims, {}), return_type::ERROR);
  ASSERT_EQ(system.on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(Start(system, {"elbow/position"}), return_type::OK);
  EXPECT_EQ(system.write(time, period), return_type::OK);
  EXPECT_EQ(wire->written_.size(), before);
}

TEST_F(BoardSystemTest, OverlappingStartsCannotCompleteAPartialClaim) {
  ASSERT_NO_FATAL_FAILURE(ConfigureFeetech());
  const auto before = wire->written_.size();
  ASSERT_EQ(Start(system, {claims[0]}), return_type::OK);
  const std::vector<std::string> overlapping{claims[0], claims[0], claims[1]};
  EXPECT_EQ(system.prepare_command_mode_switch(overlapping, {claims[0]}), return_type::ERROR);
  ASSERT_EQ(system.prepare_command_mode_switch({claims[0]}, {claims[0]}), return_type::OK);
  ASSERT_EQ(system.perform_command_mode_switch({claims[0]}, {claims[0]}), return_type::OK);
  EXPECT_EQ(system.write(time, period), return_type::OK);
  EXPECT_EQ(wire->written_.size(), before);
}

TEST_F(BoardSystemTest, StartMustMatchThePreparedInterfacesInTheCurrentLifecycle) {
  ASSERT_NO_FATAL_FAILURE(ConfigureFeetech());
  const auto before = wire->written_.size();
  ASSERT_EQ(system.prepare_command_mode_switch({claims[0]}, {}), return_type::OK);
  EXPECT_EQ(system.perform_command_mode_switch(claims, {}), return_type::ERROR);
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(system.on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(system.perform_command_mode_switch(claims, {}), return_type::ERROR);
  EXPECT_EQ(wire->written_.size(), before);
}

TEST_F(BoardSystemTest, SkippedUpdateDuringPreparedStopDisablesWithoutSendingAPartialBatch) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  const auto before = wire->written_.size();
  ASSERT_EQ(system.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  EXPECT_EQ(wire->written_.size(), before);
  ASSERT_TRUE(commands[0]->set_value(0.5));
  wire->Reply(11);
  wire->Reply(12);
  EXPECT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(wire->written_.size(), before + 2);
  EXPECT_EQ(wire->written_[before], ft::BuildWritePacket(11, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
  EXPECT_TRUE(std::isnan(commands[0]->get_optional().value()));
  EXPECT_EQ(system.perform_command_mode_switch({}, {claims[1]}), return_type::OK);
  EXPECT_EQ(wire->written_.size(), before + 2);
}

TEST_F(BoardSystemTest, PreparedStopDoesNotExcuseAnUnrelatedMissingCommand) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  ASSERT_EQ(system.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_TRUE(commands[1]->set_value(1.25));
  wire->Reply(11);
  wire->Reply(12);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
}

TEST_F(BoardSystemTest, StopPreparedAfterUpdateAppliesToTheNextPartialBatch) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  Command(0.5, 1.25);
  ASSERT_EQ(system.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  wire->Reply(12);
  wire->Reply(11);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  Positions();
  ASSERT_EQ(system.read(time, period), return_type::OK);
  const auto before = wire->written_.size();
  ASSERT_TRUE(commands[0]->set_value(0.6));
  wire->Reply(11);
  wire->Reply(12);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  EXPECT_EQ(system.perform_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_EQ(wire->written_.size(), before + 2);
  EXPECT_EQ(wire->written_[before], ft::BuildWritePacket(11, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
}

TEST_F(BoardSystemTest, StopPreparedDuringUpdateAllowsTheInFlightBatchToFinish) {
  ASSERT_NO_FATAL_FAILURE(ActivateMock());
  ASSERT_TRUE(commands[0]->set_value(0.5));
  ASSERT_EQ(system.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_TRUE(commands[1]->set_value(1.25));
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  EXPECT_NEAR(states[1]->get_optional().value(), 1.25, 1e-6);
  ASSERT_TRUE(commands[0]->set_value(0.6));
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.perform_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  EXPECT_NEAR(states[0]->get_optional().value(), 0.5, 1e-6);
}

TEST_F(BoardSystemTest, StopAllowanceExpiresAfterTheNextControllerUpdate) {
  ASSERT_NO_FATAL_FAILURE(ActivateMock());
  Command(0.5, 1.25);
  ASSERT_EQ(system.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  Command(0.6, 1.2);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  ASSERT_TRUE(commands[0]->set_value(0.7));
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
}

TEST_F(BoardSystemTest, AbandonedStopDoesNotExcuseALaterPartialBatch) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  ASSERT_EQ(system.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  Positions();
  ASSERT_EQ(system.read(time, period), return_type::OK);
  ASSERT_TRUE(commands[0]->set_value(0.5));
  wire->Reply(11);
  wire->Reply(12);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
}

TEST_F(BoardSystemTest, AbandonedStopAfterDisarmRejectsCommandsUntilRecovery) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  ASSERT_EQ(system.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_TRUE(commands[0]->set_value(0.5));
  wire->Reply(11);
  wire->Reply(12);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  Positions();
  ASSERT_EQ(system.read(time, period), return_type::OK);
  const auto before = wire->written_.size();
  Command(0.6, 1.25);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  EXPECT_EQ(wire->written_.size(), before);
}

TEST_F(BoardSystemTest, UnrelatedRestartCannotRearmAfterAnAbandonedStop) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  ASSERT_EQ(system.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_TRUE(commands[0]->set_value(0.5));
  wire->Reply(11);
  wire->Reply(12);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  Positions();
  ASSERT_EQ(system.read(time, period), return_type::OK);
  const auto before = wire->written_.size();
  EXPECT_EQ(system.prepare_command_mode_switch({claims[0]}, {claims[0]}), return_type::ERROR);
  EXPECT_EQ(system.perform_command_mode_switch({claims[0]}, {claims[0]}), return_type::ERROR);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  EXPECT_EQ(wire->written_.size(), before);
}

TEST_F(BoardSystemTest, StoppingAnotherJointCannotHideAnAbandonedStop) {
  ASSERT_NO_FATAL_FAILURE(ActivateMock());
  ASSERT_EQ(system.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_TRUE(commands[0]->set_value(0.5));
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.perform_command_mode_switch({}, {claims[0]}), return_type::OK);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  EXPECT_EQ(Start(system, {claims[0]}), return_type::ERROR);
}

TEST_F(BoardSystemTest, DeactivationBeforeTheNextWriteCannotClearAnAbandonedStop) {
  ASSERT_NO_FATAL_FAILURE(ActivateMock());
  ASSERT_EQ(system.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_TRUE(commands[0]->set_value(0.5));
  ASSERT_EQ(system.write(time, period), return_type::OK);
  EXPECT_EQ(system.on_deactivate(state), CallbackReturn::FAILURE);
  EXPECT_EQ(system.on_activate(state), CallbackReturn::ERROR);
}

TEST_F(BoardSystemTest, MatchingRestartCanCompleteAPendingStop) {
  ASSERT_NO_FATAL_FAILURE(ActivateMock());
  ASSERT_EQ(system.prepare_command_mode_switch({claims[1]}, {claims[1]}), return_type::OK);
  ASSERT_TRUE(commands[0]->set_value(0.5));
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.perform_command_mode_switch({claims[1]}, {claims[1]}), return_type::OK);
  Command(0.6, 1.25);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  EXPECT_NEAR(states[1]->get_optional().value(), 1.25, 1e-6);
}

TEST_F(BoardSystemTest, AbandonedStopFaultRequiresExplicitRecovery) {
  ASSERT_NO_FATAL_FAILURE(ActivateMock());
  ASSERT_EQ(system.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_TRUE(commands[0]->set_value(0.5));
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  ASSERT_EQ(system.write(time, period), return_type::ERROR);

  ASSERT_EQ(system.perform_command_mode_switch({}, claims), return_type::OK);
  EXPECT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::ERROR);
  EXPECT_EQ(system.perform_command_mode_switch(claims, {}), return_type::ERROR);
  Command(0.6, 1.25);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  ASSERT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(system.on_activate(state), CallbackReturn::ERROR);

  ASSERT_EQ(system.on_cleanup(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(system.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(system.on_activate(state), CallbackReturn::SUCCESS);
  Command(0.6, 1.25);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  EXPECT_DOUBLE_EQ(states[0]->get_optional().value(), 0);
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(system.perform_command_mode_switch(claims, {}), return_type::OK);
  Command(0.7, 1.2);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(system.read(time, period), return_type::OK);
  EXPECT_NEAR(states[0]->get_optional().value(), 0.7, 1e-6);
}

TEST_F(BoardSystemTest, LostClaimDisablesTheBoardUntilReclaimedWithFreshFeedback) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  const auto before = wire->written_.size();
  Command(0.7, 1.1);
  ASSERT_EQ(system.perform_command_mode_switch({}, {"other/position"}), return_type::OK);
  EXPECT_DOUBLE_EQ(commands[1]->get_optional().value(), 1.1);
  wire->Reply(11);
  wire->Reply(12);
  ASSERT_EQ(system.perform_command_mode_switch({}, {"wrist/position"}), return_type::OK);
  ASSERT_EQ(wire->written_.size(), before + 2);
  EXPECT_EQ(wire->written_[before], ft::BuildWritePacket(11, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
  Command(0.5, 1.2);
  EXPECT_EQ(system.write(time, period), return_type::OK);
  EXPECT_EQ(wire->written_.size(), before + 2);
  wire->Hold(12, 1024, 100);
  wire->Hold(11, 768, 100);
  Positions();
  ASSERT_EQ(Start(system, {"wrist/position"}), return_type::OK);
  EXPECT_TRUE(std::isnan(commands[1]->get_optional().value()));
  const auto armed = wire->written_.size();
  EXPECT_EQ(system.write(time, period), return_type::OK);
  EXPECT_EQ(wire->written_.size(), armed);
  Command(0.6, 1.2);
  wire->Reply(12);
  wire->Reply(11);
  EXPECT_EQ(system.write(time, period), return_type::OK);
  EXPECT_EQ(wire->written_.size(), armed + 2);
  wire->Reply(11);
  wire->Reply(12);
}

TEST_F(BoardSystemTest, WrongModelOnlyDisablesPreviouslyActivatedJoints) {
  ASSERT_NO_FATAL_FAILURE(ConfigureFeetech());
  wire->Hold(12, 1024, 100);
  wire->Reply(11, {1, 0});
  wire->Reply(11, {0});
  wire->Reply(11, {0, 0, 255, 15});
  wire->Reply(12);
  EXPECT_EQ(Start(system, claims), return_type::ERROR);
  const auto& packets = wire->written_;
  EXPECT_EQ(
      std::count(
          packets.begin(), packets.end(), ft::BuildWritePacket(11, ft::kRegTorqueEnable, {0})),
      0);
  EXPECT_EQ(packets.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(system.on_error(state), CallbackReturn::SUCCESS);
}

TEST_F(BoardSystemTest, FailedHoldRollsBackEachJointOnceInReverseOrder) {
  ASSERT_NO_FATAL_FAILURE(ConfigureFeetech());
  wire->Hold(12, 1024, 100);
  wire->HoldPreflight(11, 768);
  wire->Reply(11);
  wire->Reply(11, {0, 3, 0, 0, 90, 0});
  wire->Reply(11, {0, 3, 0, 0});
  wire->Reply(11);
  wire->Reply(12);
  EXPECT_EQ(Start(system, claims), return_type::ERROR);
  const auto& packets = wire->written_;
  const auto size = packets.size();
  ASSERT_GE(size, 2u);
  EXPECT_EQ(
      std::count(
          packets.begin(), packets.end(), ft::BuildWritePacket(11, ft::kRegTorqueEnable, {0})),
      1);
  EXPECT_EQ(wire->written_[size - 2], ft::BuildWritePacket(11, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  EXPECT_EQ(system.on_error(state), CallbackReturn::SUCCESS);
}

TEST_F(BoardSystemTest, FailedFirstHoldReadBlocksReuseEvenBeforeAnyGoalWrite) {
  ASSERT_NO_FATAL_FAILURE(ConfigureFeetech());
  wire->QueueResponse({});
  EXPECT_EQ(Start(system, claims), return_type::ERROR);
  EXPECT_EQ(system.on_error(state), CallbackReturn::ERROR);
  EXPECT_EQ(system.on_configure(state), CallbackReturn::ERROR);
  EXPECT_EQ(opens, 1);
}

TEST_F(BoardSystemTest, FailedFirstHoldWithUnconfirmedRollbackBlocksReuse) {
  ASSERT_NO_FATAL_FAILURE(ConfigureFeetech());
  wire->HoldPreflight(12, 1024);
  wire->QueueResponse({});
  EXPECT_EQ(Start(system, claims), return_type::ERROR);
  EXPECT_EQ(wire->write_calls_, 1);
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(system.on_error(state), CallbackReturn::ERROR);
  EXPECT_EQ(system.on_configure(state), CallbackReturn::ERROR);
}

TEST_F(BoardSystemTest, RejectedStartDoesNotFaultAnIdlePeerDuringMaintenance) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  ASSERT_EQ(peer.on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.prepare_command_mode_switch(claims, {}), return_type::ERROR);
  ASSERT_EQ(peer.on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(system.on_cleanup(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(peer.read(time, period), return_type::OK);
  EXPECT_EQ(peer.write(time, period), return_type::OK);
}

TEST_F(BoardSystemTest, ReconfiguringOneBoardInvalidatesBothPendingStarts) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  const auto before = wire->written_.size();
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(peer.on_cleanup(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(peer.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(peer.on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(system.perform_command_mode_switch(claims, {}), return_type::ERROR);
  EXPECT_EQ(peer.perform_command_mode_switch(claims, {}), return_type::ERROR);
  EXPECT_EQ(wire->written_.size(), before);
}

TEST_F(BoardSystemTest, AbandonedPreparationAllowsMaintenanceAndAFreshSwitch) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.on_deactivate(state), CallbackReturn::SUCCESS);
  wire->Reply(12, {0, 4});
  ASSERT_EQ(system.read(time, period), return_type::OK);
  ASSERT_EQ(peer.on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.prepare_command_mode_switch(claims, {}), return_type::OK);
  wire->Hold(12, 1024, 100);
  wire->Reply(12, {0, 4});
  ASSERT_EQ(system.perform_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.perform_command_mode_switch(claims, {}), return_type::OK);
  wire->Reply(12);
  EXPECT_EQ(system.perform_command_mode_switch({}, claims), return_type::OK);
  EXPECT_EQ(peer.perform_command_mode_switch({}, claims), return_type::OK);
}

TEST_F(BoardSystemTest, WithdrawalDuringPerformDisarmsAnAlreadyStartedPeer) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  ASSERT_EQ(system.prepare_command_mode_switch({claims[0]}, {}), return_type::OK);
  ASSERT_EQ(peer.prepare_command_mode_switch({claims[1]}, {}), return_type::OK);
  wire->Hold(12, 1024, 100);
  wire->Reply(12, {0, 4});
  ASSERT_EQ(system.perform_command_mode_switch({claims[0]}, {}), return_type::OK);
  ASSERT_EQ(peer.on_deactivate(state), CallbackReturn::SUCCESS);
  wire->Reply(12);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
}

TEST_F(BoardSystemTest, AbandonedStartCannotOutliveAnotherControllersStartAndStop) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(Start(peer, {claims[1]}), return_type::OK);
  ASSERT_EQ(peer.prepare_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_EQ(peer.perform_command_mode_switch({}, {claims[1]}), return_type::OK);
  ASSERT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(peer.read(time, period), return_type::OK);
}

TEST_F(BoardSystemTest, AbandonedStartCannotWithdrawAnIndependentActivePeer) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(Start(peer, {claims[1]}), return_type::OK);
  ASSERT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(peer.read(time, period), return_type::OK);
  ASSERT_TRUE(commands[1]->set_value(1.2));
  EXPECT_EQ(peer.write(time, period), return_type::OK);
}

TEST_F(BoardSystemTest, AbandonedSingleBoardStartAllowsAFreshCoordinatedStart) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  ASSERT_EQ(peer.prepare_command_mode_switch({claims[1]}, {}), return_type::OK);
  ASSERT_EQ(system.prepare_command_mode_switch({claims[0]}, {}), return_type::OK);
  ASSERT_EQ(peer.prepare_command_mode_switch({claims[1]}, {}), return_type::OK);
  wire->Hold(12, 1024, 100);
  wire->Reply(12, {0, 4});
  ASSERT_EQ(system.perform_command_mode_switch({claims[0]}, {}), return_type::OK);
  ASSERT_EQ(peer.perform_command_mode_switch({claims[1]}, {}), return_type::OK);
  wire->Reply(12);
  EXPECT_EQ(system.perform_command_mode_switch({}, claims), return_type::OK);
  EXPECT_EQ(peer.perform_command_mode_switch({}, claims), return_type::OK);
}

TEST_F(BoardSystemTest, RejectedStartCannotWithdrawAnIndependentActivePeer) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  ASSERT_EQ(peer.on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(Start(peer, {claims[1]}), return_type::OK);
  ASSERT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(peer.read(time, period), return_type::OK);
  ASSERT_TRUE(commands[1]->set_value(1.2));
  EXPECT_EQ(peer.write(time, period), return_type::OK);
}

TEST_F(BoardSystemTest, WithdrawalBetweenPrepareAndPerformPreventsPeerEnable) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(system.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(peer.perform_command_mode_switch(claims, {}), return_type::ERROR);
  EXPECT_EQ(peer.write(time, period), return_type::ERROR);
}

TEST_F(BoardSystemTest, StoppingBeforeHardwareDeactivationKeepsThePeerAvailable) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  ASSERT_EQ(peer.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.perform_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.perform_command_mode_switch({}, claims), return_type::OK);
  ASSERT_EQ(peer.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(peer.prepare_command_mode_switch(claims, {}), return_type::ERROR);
  wire->Reply(12, {0, 4});
  EXPECT_EQ(system.read(time, period), return_type::OK);
}

TEST_F(BoardSystemTest, FailedHoldWithdrawsAPeerAlreadyArmedDuringTheSwitch) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  ASSERT_EQ(peer.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.perform_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_TRUE(commands[1]->set_value(1.1));

  const auto before = wire->written_.size();
  wire->QueueResponse({});
  EXPECT_EQ(system.perform_command_mode_switch(claims, {}), return_type::ERROR);
  EXPECT_EQ(wire->written_.size(), before + 1);
  EXPECT_EQ(peer.write(time, period), return_type::ERROR);
  EXPECT_TRUE(std::isnan(commands[1]->get_optional().value()));
  EXPECT_EQ(peer.perform_command_mode_switch(claims, {}), return_type::ERROR);
  EXPECT_EQ(peer.on_error(state), CallbackReturn::SUCCESS);
}

TEST_F(BoardSystemTest, LaterBoardRejectionInhibitsTheNextWriteButCannotRecallTheFirst) {
  BoardSystem peer;
  ASSERT_NO_FATAL_FAILURE(ConfigureBoardPair(peer));
  wire->Hold(12, 1024, 100);
  wire->Reply(12, {0, 4});
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.prepare_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(system.perform_command_mode_switch(claims, {}), return_type::OK);
  ASSERT_EQ(peer.perform_command_mode_switch(claims, {}), return_type::OK);
  const auto before = wire->written_.size();
  Command(kSts3215Ticks.ToRadians(256), 2.5);
  wire->Reply(12);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  ASSERT_EQ(wire->written_.size(), before + 1);
  EXPECT_EQ(wire->written_.back(),
            ft::BuildWritePacket(12, ft::kRegGoalPosition, {0, 1, 0, 0, 100, 0}));
  ASSERT_EQ(peer.write(time, period), return_type::ERROR);
  EXPECT_EQ(wire->written_.size(), before + 1);

  Command(0.7, 1.25);
  wire->Reply(12);
  EXPECT_EQ(system.read(time, period), return_type::ERROR);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  ASSERT_EQ(wire->written_.size(), before + 2);
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
  EXPECT_TRUE(std::isnan(commands[0]->get_optional().value()));
  EXPECT_EQ(system.perform_command_mode_switch(claims, {}), return_type::ERROR);
}

TEST_F(BoardSystemTest, RepeatedStopCannotAcknowledgeAnUnconfirmedDisable) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech(0));
  wire->Reply(11, {1});
  wire->Reply(12);
  EXPECT_EQ(system.perform_command_mode_switch({}, {claims[0]}), return_type::ERROR);
  const auto packets = wire->written_.size();
  EXPECT_EQ(system.perform_command_mode_switch({}, {claims[1]}), return_type::ERROR);
  EXPECT_EQ(system.perform_command_mode_switch(claims, {}), return_type::ERROR);
  EXPECT_EQ(system.on_shutdown(state), CallbackReturn::ERROR);
  EXPECT_EQ(wire->written_.size(), packets);
}

TEST_F(BoardSystemTest, DeactivationWaitsForAnInFlightModeSwitchAndDisablesBothMotors) {
  using namespace std::chrono_literals;
  struct PausedBus : robot::board::FakeFeetechBus {
    bool pause = false;
    std::promise<void> entered;
    std::promise<void> resume;
    absl::StatusOr<std::vector<uint8_t>> SendAndReceive(const std::vector<uint8_t>& command,
                                                        size_t size) override {
      if (pause) {
        pause = false;
        entered.set_value();
        if (resume.get_future().wait_for(5s) != std::future_status::ready)
          return absl::DeadlineExceededError("Test did not resume hold");
      }
      return FakeFeetechBus::SendAndReceive(command, size);
    }
  };
  auto bus = std::make_shared<PausedBus>();
  wire = bus;
  ASSERT_NO_FATAL_FAILURE(ConfigureFeetech());
  wire->Hold(12, 1024, 100);
  wire->Hold(11, 768, 100);
  Positions();
  wire->Reply(11);
  wire->Reply(12);
  bus->pause = true;
  ASSERT_EQ(system.prepare_command_mode_switch(claims, {}), return_type::OK);
  auto start = std::async(std::launch::async,
                          [&] { return system.perform_command_mode_switch(claims, {}); });
  ASSERT_EQ(bus->entered.get_future().wait_for(2s), std::future_status::ready);
  std::promise<void> stopping;
  auto stop = std::async(std::launch::async, [&] {
    stopping.set_value();
    return system.on_deactivate(state);
  });
  EXPECT_EQ(stopping.get_future().wait_for(2s), std::future_status::ready);
  EXPECT_EQ(stop.wait_for(20ms), std::future_status::timeout);
  bus->resume.set_value();
  EXPECT_EQ(start.get(), return_type::OK);
  EXPECT_EQ(stop.get(), CallbackReturn::SUCCESS);
  const auto& packets = wire->written_;
  ASSERT_GE(packets.size(), 2u);
  EXPECT_EQ(packets[packets.size() - 2], ft::BuildWritePacket(11, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(packets.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
}

TEST_F(BoardSystemTest, StillEnabledSendOnlyServoBlocksReuseAndUnwindsOtherJoint) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech(0));
  const auto before = wire->written_.size();
  wire->Reply(11, {1});
  wire->Reply(12);
  EXPECT_EQ(system.on_deactivate(state), CallbackReturn::ERROR);
  ASSERT_EQ(wire->written_.size(), before + 3);
  EXPECT_EQ(wire->written_[before + 1], ft::BuildReadPacket(11, ft::kRegTorqueEnable, 1));
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(system.on_error(state), CallbackReturn::ERROR);
  EXPECT_EQ(system.on_configure(state), CallbackReturn::ERROR);
}

TEST_F(BoardSystemTest, RejectsPartialCommandWithoutReusingAnEarlierTarget) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  Command(0.2, 1.1);
  wire->Reply(12);
  wire->Reply(11);
  ASSERT_EQ(system.write(time, period), return_type::OK);
  const auto count = wire->written_.size();
  ASSERT_TRUE(commands[0]->set_value(0.3));
  wire->Reply(11);
  wire->Reply(12);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  ASSERT_EQ(wire->written_.size(), count + 2);
  EXPECT_EQ(wire->written_[count], ft::BuildWritePacket(11, ft::kRegTorqueEnable, {0}));
}

TEST_F(BoardSystemTest, FailedDisableStillAttemptsOtherJointsAndForbidsReactivation) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  wire->QueueResponse({});
  EXPECT_EQ(system.on_deactivate(state), CallbackReturn::ERROR);
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
  const auto count = wire->written_.size();
  EXPECT_EQ(system.on_activate(state), CallbackReturn::ERROR);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  EXPECT_EQ(wire->written_.size(), count);
  EXPECT_EQ(system.on_shutdown(state), CallbackReturn::ERROR);
  EXPECT_EQ(wire.use_count(), 1);
}

TEST_F(BoardSystemTest, InvalidSecondCommandDoesNotWriteTheFirstPosition) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  const auto before = wire->written_.size();
  Command(0.2, 1.6);
  wire->Reply(11);
  wire->Reply(12);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  ASSERT_EQ(wire->written_.size(), before + 2);
  EXPECT_EQ(wire->written_[before], ft::BuildWritePacket(11, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(system.on_activate(state), CallbackReturn::ERROR);
}

TEST_F(BoardSystemTest, RejectsUnrepresentableSecondTargetBeforeWritingTheFirst) {
  config.mutable_robot()->mutable_joint_control()->mutable_joints(1)->set_operational_lower_limit(
      0);
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  const auto before = wire->written_.size();
  Command(0.2, 1e-100);
  wire->Reply(11);
  wire->Reply(12);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  ASSERT_EQ(wire->written_.size(), before + 2);
  EXPECT_EQ(wire->written_[before], ft::BuildWritePacket(11, ft::kRegTorqueEnable, {0}));
  EXPECT_EQ(wire->written_.back(), ft::BuildWritePacket(12, ft::kRegTorqueEnable, {0}));
}

TEST_F(BoardSystemTest, LostWriteReplyBlocksCommandsAndReportsUnconfirmedDisable) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  Command(0.3, 1.2);
  wire->Reply(12);
  wire->QueueResponse({});
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  EXPECT_EQ(wire->write_calls_, 2);
  const auto before = wire->written_.size();
  Command(0.4, 1.1);
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  EXPECT_EQ(system.read(time, period), return_type::ERROR);
  EXPECT_EQ(wire->written_.size(), before);
  EXPECT_EQ(system.on_error(state), CallbackReturn::ERROR);
  EXPECT_EQ(system.on_configure(state), CallbackReturn::ERROR);
  EXPECT_EQ(wire.use_count(), 1);
}

TEST_F(BoardSystemTest, FailedInitialFeedbackRequiresRestartBeforeReconfiguration) {
  UseFeetech();
  ASSERT_NO_FATAL_FAILURE(Initialize());
  wire->Identify(11);
  wire->Identify(12);
  wire->QueueResponse({});
  EXPECT_EQ(system.on_configure(state), CallbackReturn::ERROR);
  EXPECT_EQ(wire.use_count(), 1);
  EXPECT_EQ(system.on_configure(state), CallbackReturn::ERROR);
  EXPECT_EQ(opens, 1);
}

TEST_F(BoardSystemTest, FailedReadDoesNotPublishAPartialSampleOrAllowReconfiguration) {
  ASSERT_NO_FATAL_FAILURE(ActivateFeetech());
  Command(0.1, 1.2);
  wire->Reply(12, {0, 1});
  wire->QueueResponse({});
  wire->Reply(11);
  wire->Reply(12);
  EXPECT_EQ(system.read(time, period), return_type::ERROR);
  EXPECT_DOUBLE_EQ(states[0]->get_optional().value(), kSts3215Ticks.ToRadians(1024));
  EXPECT_EQ(system.write(time, period), return_type::ERROR);
  EXPECT_EQ(system.on_error(state), CallbackReturn::ERROR);
  EXPECT_EQ(wire.use_count(), 1);
  wire->Identify(11);
  wire->Identify(12);
  Positions();
  EXPECT_EQ(system.on_configure(state), CallbackReturn::ERROR);
  EXPECT_EQ(system.on_activate(state), CallbackReturn::ERROR);
  EXPECT_EQ(opens, 1);
}

}  // namespace
}  // namespace ros2_control_adapter
