#include <fcntl.h>
#include <stdio.h>

#include <cerrno>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <string>
#include <system_error>

#include "absl/cleanup/cleanup.h"
#include "absl/status/status.h"
#include "config/config_utils.h"
#include "ros2/control/mapping.h"
#include "utils/status_macros.h"

namespace {

namespace fs = std::filesystem;

absl::Status StageFile(const fs::path& path, const std::string& contents) {
  std::ofstream file(path);
  file << contents;
  file.close();
  if (!file) return absl::InternalError("Cannot stage output: " + path.string());
  return absl::OkStatus();
}

absl::Status WriteArtifacts(fs::path dir, const ros2_control_adapter::ControlDescription& output) {
  if (dir.filename().empty()) dir = dir.parent_path();
  const auto parent = dir.parent_path();
  fs::create_directories(parent);
  auto pattern = (parent / ".joint-control-XXXXXX").string();
  if (!mkdtemp(pattern.data()))
    return absl::ErrnoToStatus(errno, "Cannot stage control artifacts in " + parent.string());
  const fs::path staging(pattern);
  absl::Cleanup cleanup = [&staging] {
    std::error_code ignored;
    fs::remove_all(staging, ignored);
  };
  const auto files = staging / "output";
  fs::create_directory(files);
  ABSL_RETURN_IF_ERROR(StageFile(files / "robot.urdf", output.urdf));
  ABSL_RETURN_IF_ERROR(StageFile(files / "controllers.yaml", output.controllers_yaml));
  if (renameat2(AT_FDCWD, files.c_str(), AT_FDCWD, dir.c_str(), RENAME_NOREPLACE) != 0)
    return absl::ErrnoToStatus(errno, "Cannot publish to new output directory " + dir.string());
  return absl::OkStatus();
}

absl::Status Generate(int argc, char** argv) {
  if (argc < 4)
    return absl::InvalidArgumentError(
        "Usage: map_joint_control PRESET MODEL.urdf NEW_OUTPUT_DIR [BOARD=VENDOR_PLUGIN ...]");
  if (!fs::is_regular_file(argv[1]) || !fs::is_regular_file(argv[2]))
    return absl::InvalidArgumentError("Preset and model must be regular files");
  ABSL_ASSIGN_OR_RETURN(auto config, config::config_util::LoadConfig(argv[1]));
  std::ifstream model(argv[2]);
  if (!model) return absl::InvalidArgumentError("Cannot read model URDF");
  const std::string urdf(std::istreambuf_iterator<char>(model), {});
  std::map<std::string, std::string> plugins;
  for (int i = 4; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto equal = arg.rfind('=');
    if (equal == std::string::npos ||
        !plugins.emplace(arg.substr(0, equal), arg.substr(equal + 1)).second)
      return absl::InvalidArgumentError("Expected unique BOARD=VENDOR_PLUGIN arguments");
  }
  ABSL_ASSIGN_OR_RETURN(auto output, ros2_control_adapter::MapJointControl(config, urdf, plugins));
  return WriteArtifacts(fs::absolute(argv[3]), output);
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
