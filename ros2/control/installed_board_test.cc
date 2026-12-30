#include <chrono>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "hardware_interface/resource_manager.hpp"
#include "rclcpp/rclcpp.hpp"

enum class Fault { kPartial, kOverdue, kAbandonedStop };

class InstalledBoardTest : public testing::TestWithParam<Fault> {};

TEST_P(InstalledBoardTest, FaultWithdrawsThePackagedBoard) {
  std::ifstream input("robot.urdf");
  ASSERT_TRUE(input);
  hardware_interface::ResourceManagerParams params;
  params.robot_description.assign(std::istreambuf_iterator<char>(input), {});
  params.clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  params.activate_all = true;
  hardware_interface::ResourceManager manager(params, true);
  ASSERT_TRUE(manager.are_components_initialized());
  ASSERT_EQ(manager.command_interface_keys().size(), 2u);
  ASSERT_EQ(manager.state_interface_keys().size(), 2u);

  const std::vector<std::string> claims{"wrist/position", "elbow/position"};
  auto wrist = manager.claim_command_interface("wrist/position");
  auto elbow = manager.claim_command_interface("elbow/position");
  auto position = manager.claim_state_interface("elbow/position");
  ASSERT_TRUE(manager.prepare_command_mode_switch(claims, {}));
  ASSERT_TRUE(manager.perform_command_mode_switch(claims, {}));
  const rclcpp::Time time(0);
  const rclcpp::Duration period(0, 10000000);
  ASSERT_EQ(manager.read(time, period).result, hardware_interface::return_type::OK);
  if (GetParam() == Fault::kPartial) {
    ASSERT_TRUE(wrist.set_value(0.5));
    ASSERT_TRUE(elbow.set_value(1.25));
    ASSERT_EQ(manager.write(time, period).result, hardware_interface::return_type::OK);
    ASSERT_EQ(manager.write(time, period).result, hardware_interface::return_type::OK);
    ASSERT_EQ(manager.read(time, period).result, hardware_interface::return_type::OK);
    EXPECT_NEAR(position.get_optional().value(), 1.25, 1e-6);
  }

  ASSERT_TRUE(wrist.set_value(0.25));
  if (GetParam() == Fault::kOverdue) {
    ASSERT_TRUE(elbow.set_value(1.25));
    std::this_thread::sleep_for(std::chrono::milliseconds(12));
  } else if (GetParam() == Fault::kAbandonedStop) {
    ASSERT_TRUE(manager.prepare_command_mode_switch({}, {"elbow/position"}));
    ASSERT_EQ(manager.write(time, period).result, hardware_interface::return_type::OK);
    ASSERT_EQ(manager.read(time, period).result, hardware_interface::return_type::OK);
    ASSERT_TRUE(wrist.set_value(0.6));
    ASSERT_TRUE(elbow.set_value(1.25));
  }
  const auto fault = manager.write(time, period);
  EXPECT_EQ(fault.result, hardware_interface::return_type::ERROR);
  EXPECT_EQ(fault.failed_hardware_names, std::vector<std::string>{"joshua_board_1"});
  EXPECT_FALSE(manager.command_interface_is_available("wrist/position"));
  EXPECT_FALSE(manager.command_interface_is_available("elbow/position"));
}

INSTANTIATE_TEST_SUITE_P(Faults,
                         InstalledBoardTest,
                         testing::Values(Fault::kPartial, Fault::kOverdue, Fault::kAbandonedStop));
