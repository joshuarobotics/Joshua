#include "ros2/control/mapping.h"

#include <algorithm>
#include <exception>
#include <map>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "absl/status/status.h"
#include "absl/strings/ascii.h"
#include "absl/strings/numbers.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_join.h"
#include "absl/strings/str_replace.h"
#include "config/validation.h"
#include "hardware_interface/component_parser.hpp"
#include "re2/re2.h"
#include "rmw/validate_full_topic_name.h"
#include "rmw/validate_node_name.h"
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
  for (const auto& joint : control.joints()) controlled.insert(config::ModelJointName(joint));
  config::PhysicalLayout model;
  for (auto* joint = robot.FirstChildElement("joint"); joint;
       joint = joint->NextSiblingElement("joint")) {
    const char* name = joint->Attribute("name");
    if (!name || !joint->Attribute("type"))
      return absl::InvalidArgumentError("URDF joint requires name and type");
    if (!controlled.count(name)) continue;
    auto* link = model.add_links();
    link->set_name(name);
    if (joint->FirstChildElement("mimic"))
      return absl::InvalidArgumentError(absl::StrCat("Cannot command mimic joint ", name));
    const auto* safety = joint->FirstChildElement("safety_controller");
    if (safety && safety->NextSiblingElement("safety_controller"))
      return absl::InvalidArgumentError(
          absl::StrCat("Duplicate URDF safety_controller for ", name));
    if (joint->Attribute("type", "fixed")) {
      link->set_joint_type(config::KinematicLink::FIXED);
      continue;
    }
    if (joint->Attribute("type", "revolute"))
      link->set_joint_type(config::KinematicLink::REVOLUTE);
    else if (joint->Attribute("type", "prismatic"))
      link->set_joint_type(config::KinematicLink::PRISMATIC);
    else
      return absl::InvalidArgumentError(absl::StrCat("Unsupported URDF joint type for ", name));
    const auto* limit = joint->FirstChildElement("limit");
    double lower, upper;
    if (!limit || limit->NextSiblingElement("limit") || !limit->Attribute("lower") ||
        !limit->Attribute("upper") || !absl::SimpleAtod(limit->Attribute("lower"), &lower) ||
        !absl::SimpleAtod(limit->Attribute("upper"), &upper))
      return absl::InvalidArgumentError(
          absl::StrCat("Expected one URDF limit with valid lower and upper bounds for ", name));
    link->set_lower_limit(lower);
    link->set_upper_limit(upper);
  }
  return model;
}

XMLElement* Param(XMLElement* parent, const char* name) {
  auto* param = parent->InsertNewChildElement("param");
  param->SetAttribute("name", name);
  return param;
}

absl::Status AddVendorBoardParameters(XMLElement* hardware,
                                      const std::string& name,
                                      const config::ResolvedControlBoard& board) {
  if (board.type != robot::board::FEETECH_BUS)
    return absl::InvalidArgumentError("Unsupported vendor board: " + name);
  const auto& serial = board.comm.serial_config();
  if (RE2::PartialMatch(serial.port(), "^ | $|[[:cntrl:]]"))
    return absl::InvalidArgumentError(
        "Vendor board " + name +
        " port requires a path without surrounding spaces or control characters");
  if (serial.post_open_settle_ms() || serial.has_io_policy())
    return absl::InvalidArgumentError("Vendor board " + name +
                                      " does not support post_open_settle_ms or io_policy");
  Param(hardware, "port")->SetText(serial.port().c_str());
  Param(hardware, "baudrate")->SetText(serial.baudrate());
  return absl::OkStatus();
}

absl::Status AddVendorJointParameters(XMLElement* element,
                                      const config::ResolvedControlJoint& joint) {
  const auto& name = joint.actuator.actuator_name();
  if (joint.actuator.motor_type() != robot::action::MOTOR_STS3215)
    return absl::InvalidArgumentError("Unsupported vendor joint: " + name);
  const auto& servo = joint.actuator.sts3215_config();
  if (servo.hold_position_on_enable() || servo.move_speed() || servo.idle_position() ||
      joint.channel.servo_bus().move_time_ms())
    return absl::InvalidArgumentError(
        "Vendor joint " + name +
        " does not support hold_position_on_enable, move_speed, idle_position or move_time_ms");
  Param(element, "servo_id")->SetText(joint.channel.servo_bus().servo_id());
  return absl::OkStatus();
}

absl::StatusOr<const char*> InterfaceName(config::JointInterface interface) {
  switch (interface) {
    case config::JointInterface::kPositionRadians:
      return "position";
  }
  return absl::InvalidArgumentError("Unsupported joint interface");
}

std::string HardwareSystemName(const std::string& board, std::set<std::string>& node_names) {
  constexpr std::string_view kParameterService = "/set_parameters_atomically";
  constexpr auto kMaxLength = std::min<size_t>(
      RMW_NODE_NAME_MAX_NAME_LENGTH, (RMW_TOPIC_MAX_NAME_LENGTH)-1 - kParameterService.size());
  static const RE2 invalid_node_character("[^A-Za-z0-9_]");
  auto base = board;
  RE2::GlobalReplace(&base, invalid_node_character, "_");
  if (absl::ascii_isdigit(base.front())) base.insert(0, "board_");
  auto name = base.substr(0, kMaxLength);
  for (int index = 2; !node_names.insert(absl::AsciiStrToLower(name)).second; ++index) {
    const auto suffix = absl::StrCat("_", index);
    name = base.substr(0, kMaxLength - suffix.size()) + suffix;
  }
  return name;
}

absl::StatusOr<XMLElement*> AddBoard(XMLElement* robot,
                                     const std::string& name,
                                     const config::ResolvedControlBoard& board,
                                     std::set<std::string>& node_names,
                                     const std::map<std::string, std::string>& vendor_plugins) {
  auto* system = robot->InsertNewChildElement("ros2_control");
  system->SetAttribute("name", HardwareSystemName(name, node_names).c_str());
  system->SetAttribute("type", "system");
  auto* hardware = system->InsertNewChildElement("hardware");
  auto* plugin = hardware->InsertNewChildElement("plugin");
  if (board.owner == config::ControlBoardOwner::kVendor) {
    const auto vendor = vendor_plugins.find(name);
    if (vendor == vendor_plugins.end() ||
        !RE2::FullMatch(vendor->second, "[A-Za-z_][A-Za-z0-9_./:-]*") ||
        vendor->second == kBoardPlugin || vendor->second == kMockPlugin)
      return absl::InvalidArgumentError("Missing or invalid vendor plugin for " + name);
    plugin->SetText(vendor->second.c_str());
    ABSL_RETURN_IF_ERROR(AddVendorBoardParameters(hardware, name, board));
  } else if (board.type == robot::board::MOCK) {
    plugin->SetText(kMockPlugin);
  } else {
    plugin->SetText(kBoardPlugin);
    Param(hardware, "board_name")->SetText(name.c_str());
  }
  return system;
}

std::string PrintUrdf(const tinyxml2::XMLDocument& document) {
  tinyxml2::XMLPrinter printer;
  document.Print(&printer);
  return printer.CStr();
}

absl::StatusOr<ControlDescription> RenderControlDescription(
    tinyxml2::XMLDocument& document,
    const config::ResolvedJointMapping& mapping,
    const std::map<std::string, std::string>& vendor_plugins) {
  for (const auto& [name, plugin] : vendor_plugins) {
    const auto board = mapping.boards.find(name);
    if (board == mapping.boards.end() || board->second.owner != config::ControlBoardOwner::kVendor)
      return absl::InvalidArgumentError("Unexpected vendor plugin for " + name);
  }

  const auto command_type = mapping.joints.front().capabilities.command;
  ABSL_ASSIGN_OR_RETURN(auto command_name, InterfaceName(command_type));
  std::map<std::string, XMLElement*> systems;
  std::set<std::string> node_names = {
      "controller_manager", "joint_state_broadcaster", "position_controller"};
  std::map<std::string, XMLElement*> mock_positions;
  std::vector<std::string> names;
  for (const auto& joint : mapping.joints) {
    const auto& board_name = joint.actuator.board_name();
    const auto& board = mapping.boards.at(board_name);
    const auto& name = config::ModelJointName(joint.actuator);
    if (joint.capabilities.command != command_type)
      return absl::InvalidArgumentError(
          "The forward controller requires a common command interface");
    ABSL_ASSIGN_OR_RETURN(auto state_name, InterfaceName(joint.capabilities.state));
    auto& system = systems[board_name];
    if (!system) {
      ABSL_ASSIGN_OR_RETURN(
          system, AddBoard(document.RootElement(), board_name, board, node_names, vendor_plugins));
    }
    auto* element = system->InsertNewChildElement("joint");
    element->SetAttribute("name", name.c_str());
    Param(element, "channel")->SetText(joint.channel.index());
    if (board.owner == config::ControlBoardOwner::kVendor)
      ABSL_RETURN_IF_ERROR(AddVendorJointParameters(element, joint));
    auto* command = element->InsertNewChildElement("command_interface");
    command->SetAttribute("name", command_name);
    const auto& range = joint.capabilities.position_limits;
    Param(command, "min")->SetText(range.lower_rad);
    Param(command, "max")->SetText(range.upper_rad);
    auto* state = element->InsertNewChildElement("state_interface");
    state->SetAttribute("name", state_name);
    if (board.type == robot::board::MOCK) {
      auto* initial = Param(state, "initial_value");
      initial->SetText(range.lower_rad);
      mock_positions.emplace(name, initial);
    }
    names.push_back("'" + absl::StrReplaceAll(name, {{"'", "''"}}) + "'");
  }

  ControlDescription output;
  output.urdf = PrintUrdf(document);
  try {
    bool updated = false;
    for (const auto& system : hardware_interface::parse_control_resources_from_urdf(output.urdf)) {
      for (const auto& [name, limits] : system.soft_limits) {
        if (!(limits.min_position <= limits.max_position))
          return absl::InvalidArgumentError("Incompatible URDF soft limits for joint " + name);
        const auto mock = mock_positions.find(name);
        if (mock != mock_positions.end()) {
          mock->second->SetText(limits.min_position);
          updated = true;
        }
      }
    }
    if (updated) output.urdf = PrintUrdf(document);
  } catch (const std::exception& error) {
    return absl::InvalidArgumentError(absl::StrCat("Invalid control description: ", error.what()));
  }
  output.controllers_yaml = absl::StrCat(
      "controller_manager:\n"
      "  ros__parameters:\n"
      "    update_rate: ",
      mapping.update_rate_hz,
      "\n"
      "    joint_state_broadcaster:\n"
      "      type: joint_state_broadcaster/JointStateBroadcaster\n"
      "    position_controller:\n"
      "      type: forward_command_controller/ForwardCommandController\n"
      "position_controller:\n"
      "  ros__parameters:\n"
      "    interface_name: ",
      command_name,
      "\n    joints: [",
      absl::StrJoin(names, ", "),
      "]\n");
  return output;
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
  const auto* robot = document.FirstChildElement("robot");
  if (!robot || robot != document.RootElement() || robot->NextSiblingElement() ||
      robot->FirstChildElement("ros2_control"))
    return absl::InvalidArgumentError(
        "Expected one URDF robot without existing ros2_control blocks");
  ABSL_ASSIGN_OR_RETURN(auto model, ReadJoints(*robot, config.robot().joint_control()));
  ABSL_ASSIGN_OR_RETURN(auto mapping, config::ValidateAndResolveJointMapping(config, model));
  return RenderControlDescription(document, mapping, vendor_plugins);
}

}  // namespace ros2_control_adapter
