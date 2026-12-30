#include "ros2/control/mapping.h"

#include <cstdio>
#include <fstream>
#include <iterator>
#include <map>
#include <string>
#include <vector>

#include "config/config_utils.h"
#include "gtest/gtest.h"
#include "hardware_interface/component_parser.hpp"
#include "rclcpp/parameter_map.hpp"
#include "rmw/validate_full_topic_name.h"
#include "rmw/validate_node_name.h"

namespace ros2_control_adapter {
namespace {

class MappingTest : public ::testing::Test {
 protected:
  void SetUp() override {
    auto parsed = config::config_util::LoadConfig("ros2/control/testdata/arm.pbtxt");
    ASSERT_TRUE(parsed.ok()) << parsed.status();
    cfg = *parsed;
    std::ifstream input("ros2/control/testdata/arm.urdf");
    ASSERT_TRUE(input);
    model.assign(std::istreambuf_iterator<char>(input), {});
  }

  void UseTwoBuses() {
    auto& robot = *cfg.mutable_robot();
    auto& board = *robot.mutable_boards(0);
    board.set_board_type(robot::board::FEETECH_BUS);
    auto* comm = board.mutable_comm();
    comm->set_comm_type(robot::comm::SERIAL);
    comm->set_transport_type(robot::comm::MESSAGE);
    auto* serial = comm->mutable_serial_config();
    serial->set_port("/offline/joshua");
    serial->set_baudrate(1000000);
    serial->set_message_adapter(robot::comm::CALLER_SIZED);
    for (auto& channel : *board.mutable_channels())
      channel.mutable_servo_bus()->set_servo_id(channel.index() + 10);
    auto* external = robot.add_boards();
    *external = board;
    external->set_name("vendor_bus");
    external->mutable_comm()->mutable_serial_config()->set_port("/offline/vendor&test");
    auto* vendor_joint = robot.mutable_joint_control()->mutable_joints(1);
    vendor_joint->set_board_name("vendor_bus");
    vendor_joint->mutable_sts3215_config()->clear_move_speed();
    robot.mutable_joint_control()->add_vendor_boards("vendor_bus");
  }

  std::map<std::string, rclcpp::Parameter> ControllerParameters(const ControlDescription& output) {
    const auto yaml = testing::TempDir() + "/controllers.yaml";
    std::ofstream(yaml) << output.controllers_yaml;
    const auto params = rclcpp::parameter_map_from_yaml_file(yaml);
    std::remove(yaml.c_str());
    std::map<std::string, rclcpp::Parameter> values;
    for (const auto& [node, parameters] : params)
      for (const auto& param : parameters) values.emplace(node + "/" + param.get_name(), param);
    return values;
  }

  config::Config cfg;
  std::string model;
};

TEST_F(MappingTest, ProducesRepeatableSharedSystemAndOrderedControllerParameters) {
  auto mapped = MapJointControl(cfg, model);
  ASSERT_TRUE(mapped.ok()) << mapped.status();
  auto again = MapJointControl(cfg, model);
  ASSERT_TRUE(again.ok()) << again.status();
  EXPECT_EQ(mapped->urdf, again->urdf);
  EXPECT_EQ(mapped->controllers_yaml, again->controllers_yaml);
  EXPECT_NE(mapped->urdf.find("<axis xyz=\"0 1 0\""), std::string::npos);

  const auto systems = hardware_interface::parse_control_resources_from_urdf(mapped->urdf);
  ASSERT_EQ(systems.size(), 1u);
  const auto& system = systems.front();
  EXPECT_EQ(system.name, "arm_bus");
  EXPECT_EQ(system.hardware_plugin_name, "mock_components/GenericSystem");
  ASSERT_EQ(system.joints.size(), 2u);
  EXPECT_EQ(system.joints[0].name, "wrist");
  EXPECT_EQ(system.joints[0].parameters.at("channel"), "2");
  EXPECT_EQ(system.joints[1].name, "elbow");
  EXPECT_EQ(system.joints[1].parameters.at("channel"), "1");
  for (const auto& joint : system.joints) {
    ASSERT_EQ(joint.command_interfaces.size(), 1u);
    EXPECT_EQ(joint.command_interfaces[0].name, "position");
    ASSERT_EQ(joint.state_interfaces.size(), 1u);
    EXPECT_EQ(joint.state_interfaces[0].name, "position");
  }
  const auto& elbow = system.joints[1].command_interfaces[0];
  EXPECT_NEAR(std::stod(elbow.min), 0.7853981633974483, 1e-12);
  EXPECT_NEAR(std::stod(elbow.max), 1.5707963267948966, 1e-12);

  const auto values = ControllerParameters(*mapped);
  EXPECT_EQ(values.at("/controller_manager/update_rate").as_int(), 100);
  EXPECT_EQ(values.at("/controller_manager/position_controller.type").as_string(),
            "forward_command_controller/ForwardCommandController");
  EXPECT_EQ(values.at("/controller_manager/joint_state_broadcaster.type").as_string(),
            "joint_state_broadcaster/JointStateBroadcaster");
  EXPECT_EQ(values.at("/position_controller/interface_name").as_string(), "position");
  EXPECT_EQ(values.at("/position_controller/joints").as_string_array(),
            (std::vector<std::string>{"wrist", "elbow"}));
}

TEST_F(MappingTest, LabelChangesLeaveExplicitModelBindingsAndArtifactsIntact) {
  const auto initial = MapJointControl(cfg, model);
  ASSERT_TRUE(initial.ok()) << initial.status();
  auto& control = *cfg.mutable_robot()->mutable_joint_control();
  control.mutable_joints(0)->set_actuator_name("Left / 手首's #2");
  const auto renamed = MapJointControl(cfg, model);
  ASSERT_TRUE(renamed.ok()) << renamed.status();
  EXPECT_EQ(renamed->urdf, initial->urdf);
  EXPECT_EQ(renamed->controllers_yaml, initial->controllers_yaml);
  control.mutable_joints(0)->set_model_joint_name("elbow");
  EXPECT_FALSE(MapJointControl(cfg, model).ok());
  control.mutable_joints(0)->set_actuator_name("wrist");
  control.mutable_joints(0)->set_model_joint_name("missing");
  EXPECT_FALSE(MapJointControl(cfg, model).ok());
}

TEST_F(MappingTest, PreservesJointNamesInUrdfAndRosParameters) {
  const std::string wrist = "1/手首's <grip> & \"roll\"";
  const std::string elbow = "x', 'extra: [one] #2";
  auto& control = *cfg.mutable_robot()->mutable_joint_control();
  control.mutable_joints(0)->set_model_joint_name(wrist);
  control.mutable_joints(1)->set_actuator_name(elbow);
  model.replace(model.find("wrist"), 5, "1/手首's &lt;grip&gt; &amp; &quot;roll&quot;");
  model.replace(model.find("elbow"), 5, elbow);
  const auto mapped = MapJointControl(cfg, model);
  ASSERT_TRUE(mapped.ok()) << mapped.status();
  const auto systems = hardware_interface::parse_control_resources_from_urdf(mapped->urdf);
  EXPECT_EQ(systems.at(0).joints.at(0).name, wrist);
  EXPECT_EQ(systems.at(0).joints.at(1).name, elbow);
  const auto values = ControllerParameters(*mapped);
  EXPECT_EQ(values.at("/position_controller/joints").as_string_array(),
            (std::vector<std::string>{wrist, elbow}));
}

TEST_F(MappingTest, ConvertsOnlyTheHardwareSystemNameToARosIdentifier) {
  UseTwoBuses();
  auto& robot = *cfg.mutable_robot();
  auto& control = *robot.mutable_joint_control();
  const std::string first = "2nd-arm.bus";
  const std::string second = "2nd arm/bus";
  robot.mutable_boards(0)->set_name(first);
  control.mutable_joints(0)->set_board_name(first);
  robot.mutable_boards(1)->set_name(second);
  control.mutable_joints(1)->set_board_name(second);
  control.set_vendor_boards(0, second);
  const auto output = MapJointControl(cfg, model, {{second, "vendor/Example"}});
  ASSERT_TRUE(output.ok()) << output.status();
  const auto systems = hardware_interface::parse_control_resources_from_urdf(output->urdf);
  EXPECT_EQ(systems.at(0).name, "board_2nd_arm_bus");
  EXPECT_EQ(systems.at(1).name, "board_2nd_arm_bus_2");
  EXPECT_EQ(systems.at(0).hardware_parameters.at("board_name"), first);
  EXPECT_EQ(systems.at(1).hardware_plugin_name, "vendor/Example");
  const std::string special = "左 & <arm> '2'";
  robot.mutable_boards(0)->set_name(special);
  control.mutable_joints(0)->set_board_name(special);
  const auto other = MapJointControl(cfg, model, {{second, "vendor/Example"}});
  ASSERT_TRUE(other.ok()) << other.status();
  const auto parsed = hardware_interface::parse_control_resources_from_urdf(other->urdf);
  EXPECT_EQ(parsed.at(0).hardware_parameters.at("board_name"), special);
  int validation;
  ASSERT_EQ(rmw_validate_node_name(parsed.at(0).name.c_str(), &validation, nullptr), RMW_RET_OK);
  EXPECT_EQ(validation, RMW_NODE_NAME_VALID);
}

TEST_F(MappingTest, KeepsModelGeometryAndRejectsIncompatibleDescriptions) {
  EXPECT_FALSE(MapJointControl(cfg, "<robot>").ok());
  EXPECT_FALSE(MapJointControl(cfg, "<robot name='absent'/>").ok());
  auto mapped = MapJointControl(cfg, model);
  ASSERT_TRUE(mapped.ok());
  EXPECT_FALSE(MapJointControl(cfg, mapped->urdf).ok());
  auto mimic = model;
  mimic.insert(mimic.find("</joint>"), "<mimic joint='wrist'/>");
  EXPECT_FALSE(MapJointControl(cfg, mimic).ok());
  for (const std::string replacement : {"type='fixed'", "type='prismatic'", "type='continuous'"}) {
    auto wrong_type = model;
    const std::string type = "type=\"revolute\"";
    wrong_type.replace(wrong_type.find(type), type.size(), replacement);
    EXPECT_FALSE(MapJointControl(cfg, wrong_type).ok());
  }
  for (const std::string upper : {"1.5", "nan", "2.4bad", ""}) {
    auto invalid_limit = model;
    invalid_limit.replace(invalid_limit.find("1.6"), 3, upper);
    EXPECT_FALSE(MapJointControl(cfg, invalid_limit).ok());
  }
  cfg.mutable_robot()->mutable_joint_control()->set_update_rate_hz(0);
  EXPECT_FALSE(MapJointControl(cfg, model).ok());
}

TEST_F(MappingTest, RejectsConflictingLimitsForTheSameJoint) {
  model.insert(model.find("</joint>"), "<limit lower='0' upper='0.9' effort='1' velocity='1'/>");
  const auto mapped = MapJointControl(cfg, model);
  ASSERT_FALSE(mapped.ok());
  EXPECT_NE(mapped.status().message().find("elbow"), std::string::npos);
}

TEST_F(MappingTest, MockInitialPositionIsInsideResolvedPositionLimits) {
  model.replace(model.find("lower=\"0\""), 9, "lower=\"0.7\"");
  const auto output = MapJointControl(cfg, model);
  ASSERT_TRUE(output.ok()) << output.status();
  const auto systems = hardware_interface::parse_control_resources_from_urdf(output->urdf);
  for (const auto& joint : systems.at(0).joints) {
    const auto& state = joint.state_interfaces.at(0);
    ASSERT_FALSE(state.initial_value.empty()) << joint.name;
    EXPECT_EQ(std::stod(state.initial_value), std::stod(joint.command_interfaces.at(0).min));
  }
}

TEST_F(MappingTest, ChecksEffectiveSoftLimitsAndStartsMockInsideTheOverlap) {
  model.insert(model.find("</joint>"),
               "<safety_controller soft_lower_limit='0.1' soft_upper_limit='0.6' "
               "k_position='20' k_velocity='1'/>");
  const auto disjoint = MapJointControl(cfg, model);
  EXPECT_FALSE(disjoint.ok());
  EXPECT_NE(disjoint.status().message().find("elbow"), std::string::npos);
  model.replace(model.find("0.6"), 3, "1.4");
  model.replace(model.find("0.1'"), 3, "0.9");
  const auto output = MapJointControl(cfg, model);
  ASSERT_TRUE(output.ok()) << output.status();
  const auto systems = hardware_interface::parse_control_resources_from_urdf(output->urdf);
  const auto& elbow = systems.at(0).joints.at(1);
  EXPECT_EQ(elbow.name, "elbow");
  EXPECT_EQ(std::stod(elbow.state_interfaces.at(0).initial_value), 0.9);
  model.insert(model.find("</joint>"),
               "<safety_controller soft_lower_limit='0.1' soft_upper_limit='0.6' "
               "k_position='20' k_velocity='1'/>");
  EXPECT_FALSE(MapJointControl(cfg, model).ok());
}

TEST_F(MappingTest, HardwareNodeNamesAreValidAndDistinctWithoutChangingBoardIdentity) {
  UseTwoBuses();
  auto& robot = *cfg.mutable_robot();
  auto& control = *robot.mutable_joint_control();
  robot.mutable_boards(0)->set_name("arm-bus");
  control.mutable_joints(0)->set_board_name("arm-bus");
  robot.mutable_boards(1)->set_name("Arm.bus");
  control.mutable_joints(1)->set_board_name("Arm.bus");
  control.set_vendor_boards(0, "Arm.bus");
  const auto output = MapJointControl(cfg, model, {{"Arm.bus", "vendor/Example"}});
  ASSERT_TRUE(output.ok()) << output.status();
  const auto systems = hardware_interface::parse_control_resources_from_urdf(output->urdf);
  ASSERT_EQ(systems.size(), 2u);
  EXPECT_EQ(systems[0].name, "arm_bus");
  EXPECT_EQ(systems[1].name, "Arm_bus_2");
  EXPECT_EQ(systems[0].hardware_parameters.at("board_name"), "arm-bus");
  EXPECT_EQ(systems[1].hardware_plugin_name, "vendor/Example");
  for (const auto& system : systems)
    EXPECT_TRUE(system.joints.at(0).state_interfaces.at(0).initial_value.empty());
}

TEST_F(MappingTest, LongBoardNamesLeaveRoomForUniqueHardwareNodeSuffixes) {
  UseTwoBuses();
  auto& robot = *cfg.mutable_robot();
  auto& control = *robot.mutable_joint_control();
  const std::string first(RMW_NODE_NAME_MAX_NAME_LENGTH + 1, 'a');
  const std::string second(RMW_NODE_NAME_MAX_NAME_LENGTH, 'A');
  robot.mutable_boards(0)->set_name(first);
  control.mutable_joints(0)->set_board_name(first);
  robot.mutable_boards(1)->set_name(second);
  control.mutable_joints(1)->set_board_name(second);
  control.set_vendor_boards(0, second);
  const auto output = MapJointControl(cfg, model, {{second, "vendor/Example"}});
  ASSERT_TRUE(output.ok()) << output.status();
  const auto systems = hardware_interface::parse_control_resources_from_urdf(output->urdf);
  ASSERT_EQ(systems.size(), 2u);
  EXPECT_EQ(systems[0].hardware_parameters.at("board_name"), first);
  EXPECT_EQ(systems[1].name, second.substr(0, systems[0].name.size() - 2) + "_2");
  for (const auto& system : systems) {
    int validation;
    ASSERT_EQ(rmw_validate_node_name(system.name.c_str(), &validation, nullptr), RMW_RET_OK);
    EXPECT_EQ(validation, RMW_NODE_NAME_VALID);
    const auto service = "/" + system.name + "/set_parameters_atomically";
    ASSERT_EQ(rmw_validate_full_topic_name(service.c_str(), &validation, nullptr), RMW_RET_OK);
    EXPECT_EQ(validation, RMW_TOPIC_VALID);
  }
}

TEST_F(MappingTest, RequiresExplicitBoundsOnlyForMappedJoints) {
  const std::string lower = "lower=\"0\"";
  model.erase(model.find(lower), lower.size());
  EXPECT_FALSE(MapJointControl(cfg, model).ok());
  cfg.mutable_robot()->mutable_joint_control()->mutable_joints()->RemoveLast();
  auto mapped = MapJointControl(cfg, model);
  ASSERT_TRUE(mapped.ok()) << mapped.status();
  EXPECT_NE(mapped->urdf.find("name=\"elbow\" type=\"revolute\""), std::string::npos);
  auto systems = hardware_interface::parse_control_resources_from_urdf(mapped->urdf);
  ASSERT_EQ(systems.size(), 1u);
  ASSERT_EQ(systems.front().joints.size(), 1u);
  EXPECT_EQ(systems.front().joints.front().name, "wrist");
}

TEST_F(MappingTest, SerializedLimitsPreserveExactRadianEndpoints) {
  auto* elbow = cfg.mutable_robot()->mutable_joint_control()->mutable_joints(1);
  elbow->set_operational_lower_limit(504);
  elbow->set_operational_upper_limit(895);
  auto mapped = MapJointControl(cfg, model);
  ASSERT_TRUE(mapped.ok()) << mapped.status();
  const auto systems = hardware_interface::parse_control_resources_from_urdf(mapped->urdf);
  const auto& position = systems.at(0).joints.at(1).command_interfaces.at(0);
  EXPECT_EQ(std::stod(position.min), 0.77312631709436308);
  EXPECT_EQ(std::stod(position.max), 1.3729128051576489);
}

TEST_F(MappingTest, RejectsUnrepresentedVendorSettingsWithoutRestrictingJoshua) {
  UseTwoBuses();
  auto& robot = *cfg.mutable_robot();
  auto& vendor = *robot.mutable_boards(1);
  auto& serial = *vendor.mutable_comm()->mutable_serial_config();
  auto& channel = *vendor.mutable_channels(0)->mutable_servo_bus();
  auto& motor = *robot.mutable_joint_control()->mutable_joints(1)->mutable_sts3215_config();
  const auto map = [&] { return MapJointControl(cfg, model, {{"vendor_bus", "vendor/Example"}}); };
  ASSERT_TRUE(map().ok());
  serial.set_post_open_settle_ms(2000);
  EXPECT_FALSE(map().ok());
  serial.clear_post_open_settle_ms();
  serial.mutable_io_policy()->set_transaction_timeout_ms(200);
  EXPECT_FALSE(map().ok());
  serial.clear_io_policy();
  channel.set_move_time_ms(500);
  EXPECT_FALSE(map().ok());
  channel.clear_move_time_ms();
  motor.set_idle_position(600);
  EXPECT_FALSE(map().ok());
  motor.clear_idle_position();
  motor.set_move_speed(350);
  EXPECT_FALSE(map().ok());
  motor.set_hold_position_on_enable(true);
  EXPECT_FALSE(map().ok());
  robot.mutable_joint_control()->clear_vendor_boards();
  channel.set_move_time_ms(500);
  serial.set_post_open_settle_ms(2000);
  auto joshua = MapJointControl(cfg, model);
  EXPECT_TRUE(joshua.ok()) << joshua.status();
}

TEST_F(MappingTest, VendorPortSurvivesTheHardwareParserExactly) {
  UseTwoBuses();
  auto* serial = cfg.mutable_robot()->mutable_boards(1)->mutable_comm()->mutable_serial_config();
  const auto map = [&] { return MapJointControl(cfg, model, {{"vendor_bus", "vendor/Example"}}); };
  for (const char* path :
       {"/offline/joshua ", " /offline/joshua", "/offline/a\rb", "/offline/a\tb"}) {
    serial->set_port(path);
    const auto mapped = map();
    ASSERT_FALSE(mapped.ok()) << path;
    EXPECT_NE(mapped.status().message().find("port"), std::string::npos);
  }
  serial->set_port("/offline/arm & gripper");
  const auto mapped = map();
  ASSERT_TRUE(mapped.ok()) << mapped.status();
  const auto systems = hardware_interface::parse_control_resources_from_urdf(mapped->urdf);
  ASSERT_EQ(systems.size(), 2u);
  EXPECT_EQ(systems[1].hardware_parameters.at("port"), serial->port());
}

TEST_F(MappingTest, SeparatesJoshuaAndVendorBusOwnershipWithoutOpeningPorts) {
  UseTwoBuses();
  EXPECT_FALSE(MapJointControl(cfg, model).ok());
  EXPECT_FALSE(MapJointControl(cfg, model, {{"arm_bus", "vendor/Example"}}).ok());
  EXPECT_FALSE(
      MapJointControl(cfg, model, {{"vendor_bus", "vendor/Example"}, {"arm_bus", "vendor/Other"}})
          .ok());
  EXPECT_FALSE(MapJointControl(cfg, model, {{"vendor_bus", "joshua_control/BoardSystem"}}).ok());
  EXPECT_FALSE(MapJointControl(cfg, model, {{"vendor_bus", "mock_components/GenericSystem"}}).ok());
  EXPECT_FALSE(MapJointControl(cfg, model, {{"vendor_bus", "bad</plugin>"}}).ok());
  auto mapped = MapJointControl(cfg, model, {{"vendor_bus", "vendor/Example"}});
  ASSERT_TRUE(mapped.ok()) << mapped.status();
  const auto systems = hardware_interface::parse_control_resources_from_urdf(mapped->urdf);
  ASSERT_EQ(systems.size(), 2u);
  EXPECT_EQ(systems[0].hardware_plugin_name, "joshua_control/BoardSystem");
  EXPECT_EQ(systems[0].hardware_parameters.at("board_name"), "arm_bus");
  EXPECT_EQ(systems[0].hardware_parameters.count("port"), 0u);
  EXPECT_EQ(systems[1].hardware_plugin_name, "vendor/Example");
  EXPECT_EQ(systems[1].hardware_parameters.at("port"), "/offline/vendor&test");
  EXPECT_EQ(systems[1].hardware_parameters.at("baudrate"), "1000000");
  ASSERT_EQ(systems[1].joints.size(), 1u);
  EXPECT_EQ(systems[1].joints[0].parameters.at("servo_id"), "11");
  cfg.mutable_robot()->mutable_boards(1)->mutable_comm()->mutable_serial_config()->set_port(
      "/offline/joshua");
  EXPECT_FALSE(MapJointControl(cfg, model, {{"vendor_bus", "vendor/Example"}}).ok());
}

TEST_F(MappingTest, EmitsSharedVendorChannelsInPresetOrderWithIndependentServoIds) {
  UseTwoBuses();
  auto& robot = *cfg.mutable_robot();
  auto& control = *robot.mutable_joint_control();
  control.set_update_rate_hz(250);
  auto& wrist = *control.mutable_joints(0);
  wrist.set_board_name("vendor_bus");
  wrist.set_channel(27);
  wrist.mutable_sts3215_config()->clear_move_speed();
  auto& channel = *robot.mutable_boards(1)->mutable_channels(1);
  channel.set_index(27);
  channel.mutable_servo_bus()->set_servo_id(7);
  const auto map = [&] { return MapJointControl(cfg, model, {{"vendor_bus", "vendor/Example"}}); };
  const auto output = map();
  ASSERT_TRUE(output.ok()) << output.status();
  const auto systems = hardware_interface::parse_control_resources_from_urdf(output->urdf);
  ASSERT_EQ(systems.size(), 1u);
  EXPECT_EQ(systems[0].name, "vendor_bus");
  ASSERT_EQ(systems[0].joints.size(), 2u);
  EXPECT_EQ(systems[0].joints[0].name, "wrist");
  EXPECT_EQ(systems[0].joints[0].parameters.at("channel"), "27");
  EXPECT_EQ(systems[0].joints[0].parameters.at("servo_id"), "7");
  EXPECT_EQ(systems[0].joints[1].name, "elbow");
  EXPECT_EQ(systems[0].joints[1].parameters.at("servo_id"), "11");
  EXPECT_NE(output->controllers_yaml.find("update_rate: 250\n"), std::string::npos);
  control.mutable_joints(1)->mutable_sts3215_config()->set_move_speed(10);
  EXPECT_FALSE(map().ok());
}

}  // namespace
}  // namespace ros2_control_adapter
