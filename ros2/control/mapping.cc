#include "ros2/control/mapping.h"

#include <exception>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "absl/status/status.h"
#include "absl/strings/numbers.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_join.h"
#include "config/validation.h"
#include "hardware_interface/component_parser.hpp"
#include "re2/re2.h"
#include "robot/board/factory/board_resolver.h"
#include "tinyxml2.h"
#include "utils/status_macros.h"

namespace ros2_control_adapter {
namespace {

using tinyxml2::XMLElement;

constexpr char kBoardPlugin[] = "joshua_control/BoardSystem";
constexpr char kMockPlugin[] = "mock_components/GenericSystem";

absl::StatusOr<config::PhysicalLayout> ReadJoints(const XMLElement& robot,
                                                  const config::JointControl& control) {
  std::set<std::string> controlled;
  for (const auto& joint : control.joints()) controlled.insert(joint.actuator_name());
  config::PhysicalLayout model;
  for (auto* joint = robot.FirstChildElement("joint"); joint;
       joint = joint->NextSiblingElement("joint")) {
    const char* name = joint->Attribute("name");
    if (!name || !joint->Attribute("type"))
      return absl::InvalidArgumentError("URDF joint requires name and type");
    if (!controlled.count(name)) continue;
    auto* link = model.add_links();
    link->set_name(name);
    if (!joint->Attribute("type", "revolute") || joint->FirstChildElement("mimic")) continue;
    const auto* limit = joint->FirstChildElement("limit");
    double lower, upper;
    if (!limit || limit->NextSiblingElement("limit") || !limit->Attribute("lower") ||
        !limit->Attribute("upper") || !absl::SimpleAtod(limit->Attribute("lower"), &lower) ||
        !absl::SimpleAtod(limit->Attribute("upper"), &upper))
      return absl::InvalidArgumentError(
          absl::StrCat("Expected one URDF limit with valid lower and upper bounds for ", name));
    link->set_joint_type(config::KinematicLink::REVOLUTE);
    link->set_lower_limit(lower);
    link->set_upper_limit(upper);
  }
  return model;
}

absl::Status ValidateVendorParameters(const robot::board::Board& board,
                                      const robot::board::Channel& channel,
                                      const robot::action::Actuator& joint) {
  const auto& serial = board.comm().serial_config();
  if (RE2::PartialMatch(serial.port(), "^ | $|[[:cntrl:]]"))
    return absl::InvalidArgumentError(
        "Vendor board " + board.name() +
        " port requires a path without surrounding spaces or control characters");
  if (serial.post_open_settle_ms() || serial.has_io_policy())
    return absl::InvalidArgumentError("Vendor board " + board.name() +
                                      " does not support post_open_settle_ms or io_policy");
  const auto& servo = joint.sts3215_config();
  if (servo.hold_position_on_enable() || servo.move_speed() || servo.idle_position() ||
      channel.servo_bus().move_time_ms())
    return absl::InvalidArgumentError(
        "Vendor joint " + joint.actuator_name() +
        " does not support hold_position_on_enable, move_speed, idle_position or move_time_ms");
  return absl::OkStatus();
}

XMLElement* Param(XMLElement* parent, const char* name) {
  auto* param = parent->InsertNewChildElement("param");
  param->SetAttribute("name", name);
  return param;
}

XMLElement* AddBoard(XMLElement* robot,
                     const robot::board::Board& board,
                     const std::map<std::string, std::string>& vendor_plugins) {
  auto* system = robot->InsertNewChildElement("ros2_control");
  system->SetAttribute("name", board.name().c_str());
  system->SetAttribute("type", "system");
  auto* hardware = system->InsertNewChildElement("hardware");
  auto* plugin = hardware->InsertNewChildElement("plugin");
  const auto vendor = vendor_plugins.find(board.name());
  if (vendor != vendor_plugins.end()) {
    plugin->SetText(vendor->second.c_str());
    const auto& serial = board.comm().serial_config();
    Param(hardware, "port")->SetText(serial.port().c_str());
    Param(hardware, "baudrate")->SetText(serial.baudrate());
  } else if (board.board_type() == robot::board::MOCK) {
    plugin->SetText(kMockPlugin);
  } else {
    plugin->SetText(kBoardPlugin);
    Param(hardware, "board_name")->SetText(board.name().c_str());
  }
  return system;
}

}  // namespace

absl::StatusOr<ControlDescription> MapJointControl(
    const config::Config& config,
    const std::string& urdf,
    const std::map<std::string, std::string>& vendor_plugins) {
  tinyxml2::XMLDocument document;
  if (urdf.find('\0') != std::string::npos ||
      document.Parse(urdf.data(), urdf.size()) != tinyxml2::XML_SUCCESS)
    return absl::InvalidArgumentError("Malformed URDF");
  auto* robot = document.FirstChildElement("robot");
  if (!robot || robot != document.RootElement() || robot->NextSiblingElement() ||
      robot->FirstChildElement("ros2_control"))
    return absl::InvalidArgumentError(
        "Expected one URDF robot without existing ros2_control blocks");
  const auto& control = config.robot().joint_control();
  ABSL_ASSIGN_OR_RETURN(auto model, ReadJoints(*robot, control));
  ABSL_ASSIGN_OR_RETURN(auto limits, config::ValidateAndResolveJointLimits(config, model));
  if (vendor_plugins.size() != static_cast<size_t>(control.vendor_boards_size()))
    return absl::InvalidArgumentError("Provide exactly one plugin per vendor board");
  for (const auto& name : control.vendor_boards()) {
    const auto vendor = vendor_plugins.find(name);
    if (vendor == vendor_plugins.end() ||
        !RE2::FullMatch(vendor->second, "[A-Za-z_][A-Za-z0-9_./:-]*") ||
        vendor->second == kBoardPlugin || vendor->second == kMockPlugin)
      return absl::InvalidArgumentError("Missing or invalid vendor plugin for " + name);
  }

  std::map<std::string, XMLElement*> systems;
  std::vector<std::string> names;
  for (const auto& joint : control.joints()) {
    ABSL_ASSIGN_OR_RETURN(
        auto binding,
        robot::board::ResolveChannelConfig(
            config.robot().boards(), joint.actuator_name(), joint.board_name(), joint.channel()));
    auto& system = systems[joint.board_name()];
    if (!system) system = AddBoard(robot, *binding.board, vendor_plugins);
    auto* element = system->InsertNewChildElement("joint");
    element->SetAttribute("name", joint.actuator_name().c_str());
    Param(element, "channel")->SetText(joint.channel());
    if (vendor_plugins.count(joint.board_name())) {
      ABSL_RETURN_IF_ERROR(ValidateVendorParameters(*binding.board, *binding.channel, joint));
      Param(element, "servo_id")->SetText(binding.channel->servo_bus().servo_id());
    }
    auto* command = element->InsertNewChildElement("command_interface");
    command->SetAttribute("name", "position");
    const auto& range = limits.at(joint.actuator_name());
    Param(command, "min")->SetText(range.lower_rad);
    Param(command, "max")->SetText(range.upper_rad);
    element->InsertNewChildElement("state_interface")->SetAttribute("name", "position");
    names.push_back("'" + joint.actuator_name() + "'");
  }

  tinyxml2::XMLPrinter printer;
  document.Print(&printer);
  ControlDescription output;
  output.urdf = printer.CStr();
  try {
    hardware_interface::parse_control_resources_from_urdf(output.urdf);
  } catch (const std::exception& error) {
    return absl::InvalidArgumentError(absl::StrCat("Invalid control description: ", error.what()));
  }
  output.controllers_yaml = absl::StrCat(
      "controller_manager:\n"
      "  ros__parameters:\n"
      "    update_rate: ",
      control.update_rate_hz(),
      "\n"
      "    joint_state_broadcaster:\n"
      "      type: joint_state_broadcaster/JointStateBroadcaster\n"
      "    position_controller:\n"
      "      type: forward_command_controller/ForwardCommandController\n"
      "position_controller:\n"
      "  ros__parameters:\n"
      "    interface_name: position\n"
      "    joints: [",
      absl::StrJoin(names, ", "),
      "]\n");
  return output;
}

}  // namespace ros2_control_adapter
