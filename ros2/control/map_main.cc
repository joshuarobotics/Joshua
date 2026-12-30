#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <string>

#include "absl/status/status.h"
#include "config/config_utils.h"
#include "ros2/control/mapping.h"
#include "utils/status_macros.h"

namespace {

absl::Status Generate(int argc, char** argv) {
  if (argc < 4)
    return absl::InvalidArgumentError(
        "Usage: map_joint_control PRESET MODEL.urdf OUTPUT_DIR [BOARD=VENDOR_PLUGIN ...]");
  if (!std::filesystem::is_regular_file(argv[1]) || !std::filesystem::is_regular_file(argv[2]))
    return absl::InvalidArgumentError("Preset and model must be regular files");
  ABSL_ASSIGN_OR_RETURN(auto config, config::config_util::LoadConfig(argv[1]));
  std::ifstream model(argv[2]);
  if (!model) return absl::InvalidArgumentError("Cannot read model URDF");
  const std::string urdf(std::istreambuf_iterator<char>(model), {});
  std::map<std::string, std::string> plugins;
  for (int i = 4; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto equal = arg.find('=');
    if (equal == std::string::npos ||
        !plugins.emplace(arg.substr(0, equal), arg.substr(equal + 1)).second)
      return absl::InvalidArgumentError("Expected unique BOARD=VENDOR_PLUGIN arguments");
  }
  ABSL_ASSIGN_OR_RETURN(auto output, ros2_control_adapter::MapJointControl(config, urdf, plugins));
  const std::filesystem::path dir(argv[3]);
  std::filesystem::create_directories(dir);
  const auto description_path = dir / "robot.urdf";
  const auto parameters_path = dir / "controllers.yaml";
  for (const auto& path : {description_path, parameters_path}) {
    if (std::filesystem::is_symlink(path) ||
        (std::filesystem::exists(path) &&
         (!std::filesystem::is_regular_file(path) || std::filesystem::equivalent(path, argv[1]) ||
          std::filesystem::equivalent(path, argv[2]))))
      return absl::InvalidArgumentError("Invalid output path: " + path.string());
  }
  if (std::filesystem::exists(description_path) && std::filesystem::exists(parameters_path) &&
      std::filesystem::equivalent(description_path, parameters_path))
    return absl::InvalidArgumentError("robot.urdf and controllers.yaml must be distinct files");
  std::ofstream description(description_path);
  std::ofstream parameters(parameters_path);
  description << output.urdf;
  parameters << output.controllers_yaml;
  description.close();
  parameters.close();
  if (!description || !parameters) return absl::InternalError("Cannot write control artifacts");
  return absl::OkStatus();
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto status = Generate(argc, argv);
    if (status.ok()) return 0;
    std::cerr << status << '\n';
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
  }
  return 1;
}
