#include "ros2/control/mapping.h"

#include <cstddef>
#include <exception>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "absl/status/status.h"
#include "absl/strings/numbers.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_join.h"
#include "absl/strings/str_replace.h"
#include "config/validation.h"
#include "hardware_interface/component_parser.hpp"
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

absl::Status ValidateBoardSettings(const config::ResolvedControlBoard& board,
                                   const config::ResolvedControlJoint& joint) {
  if (board.owner == config::ControlBoardOwner::kJoshua) {
    if (board.type != robot::board::MOCK && !joint.capabilities.can_enable_at_present_position)
      return absl::InvalidArgumentError("BoardSystem requires measured-position enable for " +
                                        joint.actuator.actuator_name());
    return absl::OkStatus();
  }
  const auto& serial = board.comm.serial_config();
  if (serial.post_open_settle_ms() || serial.has_io_policy())
    return absl::InvalidArgumentError("Vendor mock cannot represent serial timing settings for " +
                                      joint.actuator.board_name());
  const auto& servo = joint.actuator.sts3215_config();
  if (servo.hold_position_on_enable() || servo.move_speed() || servo.idle_position() ||
      joint.channel.servo_bus().move_time_ms())
    return absl::InvalidArgumentError("Vendor mock cannot represent motion settings for " +
                                      joint.actuator.actuator_name());
  return absl::OkStatus();
}

absl::StatusOr<const char*> InterfaceName(config::JointInterface interface) {
  switch (interface) {
    case config::JointInterface::kPositionRadians:
      return "position";
  }
  return absl::InvalidArgumentError("Unsupported joint interface");
}

XMLElement* AddBoard(XMLElement* robot,
                     const std::string& name,
                     std::size_t index,
                     const std::string& plugin) {
  auto* system = robot->InsertNewChildElement("ros2_control");
  system->SetAttribute("name", absl::StrCat("joshua_board_", index).c_str());
  system->SetAttribute("type", "system");
  auto* hardware = system->InsertNewChildElement("hardware");
  hardware->InsertNewChildElement("plugin")->SetText(plugin.c_str());
  Param(hardware, "board_name")->SetText(name.c_str());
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
    if (plugin != kMockPlugin)
      return absl::InvalidArgumentError(absl::StrCat(
          "Unsupported vendor plugin for ", name, ". Only ", kMockPlugin, " is supported offline"));
  }

  const auto command_type = mapping.joints.front().capabilities.command;
  ABSL_ASSIGN_OR_RETURN(auto command_name, InterfaceName(command_type));
  std::map<std::string, XMLElement*> systems;
  std::map<std::string, XMLElement*> mock_positions;
  std::vector<std::string> names;
  for (const auto& joint : mapping.joints) {
    const auto& board_name = joint.actuator.board_name();
    const auto& board = mapping.boards.at(board_name);
    ABSL_RETURN_IF_ERROR(ValidateBoardSettings(board, joint));
    const auto& name = config::ModelJointName(joint.actuator);
    if (joint.capabilities.command != command_type)
      return absl::InvalidArgumentError(
          "The position controller requires a common command interface");
    ABSL_ASSIGN_OR_RETURN(auto state_name, InterfaceName(joint.capabilities.state));
    std::string plugin = kBoardPlugin;
    if (board.owner == config::ControlBoardOwner::kVendor) {
      const auto choice = vendor_plugins.find(board_name);
      if (choice == vendor_plugins.end())
        return absl::InvalidArgumentError("Missing vendor plugin for " + board_name);
      plugin = choice->second;
    }
    auto& system = systems[board_name];
    if (!system) system = AddBoard(document.RootElement(), board_name, systems.size(), plugin);
    auto* element = system->InsertNewChildElement("joint");
    element->SetAttribute("name", name.c_str());
    Param(element, "channel")->SetText(joint.channel.index());
    auto* command = element->InsertNewChildElement("command_interface");
    command->SetAttribute("name", command_name);
    const auto& range = joint.capabilities.position_limits;
    Param(command, "min")->SetText(range.lower_rad);
    Param(command, "max")->SetText(range.upper_rad);
    auto* state = element->InsertNewChildElement("state_interface");
    state->SetAttribute("name", state_name);
    if (board.type == robot::board::MOCK || plugin == kMockPlugin) {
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
      "      type: joshua_control/PositionController\n"
      "position_controller:\n"
      "  ros__parameters:\n"
      "    command_timeout_ms: ",
      mapping.command_timeout_ms,
      "\n"
      "    interface_name: ",
      command_name,
      "\n    joints: [",
      absl::StrJoin(names, ", "),
      "]\n");
  return output;
}

}  // namespace

absl::StatusOr<std::vector<config::ResolvedControlJoint>> ResolveBoardJoints(
    const config::Config& config, const hardware_interface::HardwareInfo& info) {
  const auto name = info.hardware_parameters.find("board_name");
  if (name == info.hardware_parameters.end() || info.type != "system" ||
      info.hardware_plugin_name != kBoardPlugin || info.is_async || !info.sensors.empty() ||
      !info.gpios.empty() || !info.mimic_joints.empty())
    return absl::InvalidArgumentError("Expected a synchronous Joshua board with position joints");
  tinyxml2::XMLDocument document;
  if (document.Parse(info.original_xml.c_str()) != tinyxml2::XML_SUCCESS ||
      !document.FirstChildElement("robot"))
    return absl::InvalidArgumentError("Missing robot description");
  ABSL_ASSIGN_OR_RETURN(
      auto model, ReadJoints(*document.FirstChildElement("robot"), config.robot().joint_control()));
  ABSL_ASSIGN_OR_RETURN(auto mapping, config::ValidateAndResolveJointMapping(config, model));
  const auto board = mapping.boards.find(name->second);
  if (board == mapping.boards.end() || board->second.owner != config::ControlBoardOwner::kJoshua)
    return absl::InvalidArgumentError("Unknown or externally owned board: " + name->second);
  std::vector<config::ResolvedControlJoint> joints;
  for (auto& joint : mapping.joints) {
    if (joint.actuator.board_name() != name->second) continue;
    ABSL_RETURN_IF_ERROR(ValidateBoardSettings(board->second, joint));
    const auto& model_name = config::ModelJointName(joint.actuator);
    if (joints.size() >= info.joints.size())
      return absl::InvalidArgumentError("Missing board joint: " + model_name);
    const auto& declared = info.joints[joints.size()];
    const auto channel = declared.parameters.find("channel");
    const auto position = [](const auto& interfaces) {
      return interfaces.size() == 1 && interfaces.front().name == "position" &&
             interfaces.front().data_type == "double" && interfaces.front().size == 1;
    };
    if (declared.name != model_name || channel == declared.parameters.end() ||
        channel->second != std::to_string(joint.channel.index()) ||
        joint.capabilities.command != config::JointInterface::kPositionRadians ||
        joint.capabilities.state != config::JointInterface::kPositionRadians ||
        !position(declared.command_interfaces) || !position(declared.state_interfaces))
      return absl::InvalidArgumentError("Incompatible board binding for joint " + model_name);
    const auto& command = declared.command_interfaces.front();
    const auto& limits = joint.capabilities.position_limits;
    double lower, upper;
    if (!absl::SimpleAtod(command.min, &lower) || !absl::SimpleAtod(command.max, &upper) ||
        lower != limits.lower_rad || upper != limits.upper_rad || !command.initial_value.empty())
      return absl::InvalidArgumentError("Incompatible command limits for joint " + model_name);
    joints.push_back(std::move(joint));
  }
  if (joints.size() != info.joints.size())
    return absl::InvalidArgumentError("Unexpected joints on board " + name->second);
  return joints;
}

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
