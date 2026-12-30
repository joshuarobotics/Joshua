#include "ros2/control/mapping.h"

#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "config/config_utils.h"
#include "gtest/gtest.h"
#include "hardware_interface/component_parser.hpp"
#include "rclcpp/parameter_map.hpp"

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
    robot.mutable_joint_control()->mutable_joints(1)->set_board_name("vendor_bus");
    robot.mutable_joint_control()->add_vendor_boards("vendor_bus");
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

  const auto yaml = testing::TempDir() + "/controllers.yaml";
  std::ofstream(yaml) << mapped->controllers_yaml;
  const auto params = rclcpp::parameter_map_from_yaml_file(yaml);
  std::remove(yaml.c_str());
  std::map<std::string, rclcpp::Parameter> values;
  for (const auto& [node, parameters] : params)
    for (const auto& param : parameters) values.emplace(node + "/" + param.get_name(), param);
  EXPECT_EQ(values.at("/controller_manager/update_rate").as_int(), 100);
  EXPECT_EQ(values.at("/controller_manager/position_controller.type").as_string(),
            "forward_command_controller/ForwardCommandController");
  EXPECT_EQ(values.at("/controller_manager/joint_state_broadcaster.type").as_string(),
            "joint_state_broadcaster/JointStateBroadcaster");
  EXPECT_EQ(values.at("/position_controller/interface_name").as_string(), "position");
  EXPECT_EQ(values.at("/position_controller/joints").as_string_array(),
            (std::vector<std::string>{"wrist", "elbow"}));
}

TEST_F(MappingTest, KeepsModelGeometryAndRejectsIncompatibleDescriptions) {
  EXPECT_FALSE(MapJointControl(cfg, "<robot>").ok());
  EXPECT_FALSE(MapJointControl(cfg, "<robot name='absent'/>").ok());
  auto mapped = MapJointControl(cfg, model);
  ASSERT_TRUE(mapped.ok());
  EXPECT_FALSE(MapJointControl(cfg, mapped->urdf).ok());
  for (const std::string replacement : {"type='fixed'", "type='prismatic'"}) {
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

TEST_F(MappingTest, SeparatesJoshuaAndVendorBusOwnershipWithoutOpeningPorts) {
  UseTwoBuses();
  EXPECT_FALSE(MapJointControl(cfg, model).ok());
  EXPECT_FALSE(MapJointControl(cfg, model, {{"arm_bus", "vendor/Example"}}).ok());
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

}  // namespace
}  // namespace ros2_control_adapter
