#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <string>
#include <system_error>
#include <utility>

#include "absl/cleanup/cleanup.h"
#include "absl/status/status.h"
#include "config/config_utils.h"
#include "ros2/control/mapping.h"
#include "utils/status_macros.h"

namespace {

namespace fs = std::filesystem;

absl::Status StageFile(const fs::path& target,
                       const fs::path& staged,
                       const std::string& contents) {
  const auto original = fs::status(target);
  constexpr auto writes = fs::perms::owner_write | fs::perms::group_write | fs::perms::others_write;
  if (fs::exists(original) &&
      ((original.permissions() & writes) == fs::perms::none || access(target.c_str(), W_OK) != 0))
    return absl::PermissionDeniedError("Cannot replace read-only output: " + target.string());
  std::ofstream file(staged);
  file << contents;
  file.close();
  if (!file) return absl::InternalError("Cannot stage output: " + target.string());
  if (fs::exists(original))
    fs::permissions(staged,
                    original.permissions() &
                        (fs::perms::owner_all | fs::perms::group_all | fs::perms::others_all));
  return absl::OkStatus();
}

absl::Status WriteArtifacts(const fs::path& dir,
                            const fs::path& preset,
                            const fs::path& model,
                            const ros2_control_adapter::ControlDescription& output) {
  fs::create_directories(dir);
  const int fd = open(dir.c_str(), O_DIRECTORY | O_RDONLY | O_CLOEXEC);
  if (fd < 0) return absl::InternalError("Cannot open output directory: " + dir.string());
  absl::Cleanup close_directory = [fd] { close(fd); };
  if (flock(fd, LOCK_EX | LOCK_NB) != 0)
    return absl::UnavailableError("Cannot lock output directory: " + dir.string());

  const auto description = dir / "robot.urdf";
  const auto parameters = dir / "controllers.yaml";
  for (const auto& path : {description, parameters}) {
    if (fs::is_symlink(path) ||
        (fs::exists(path) && (!fs::is_regular_file(path) || fs::equivalent(path, preset) ||
                              fs::equivalent(path, model))))
      return absl::InvalidArgumentError("Invalid output path: " + path.string());
  }
  const bool replace = fs::exists(description);
  if (replace && fs::exists(parameters) && fs::equivalent(description, parameters))
    return absl::InvalidArgumentError("robot.urdf and controllers.yaml must be distinct files");

  auto pattern = (dir / ".joint-control-XXXXXX").string();
  if (!mkdtemp(pattern.data()))
    return absl::InternalError("Cannot stage control artifacts in " + dir.string());
  const fs::path staging(pattern);
  absl::Cleanup cleanup = [&staging] {
    std::error_code ignored;
    fs::remove_all(staging, ignored);
  };
  const auto new_description = staging / description.filename();
  const auto new_parameters = staging / parameters.filename();
  const auto previous = staging / "previous.urdf";
  ABSL_RETURN_IF_ERROR(StageFile(description, new_description, output.urdf));
  ABSL_RETURN_IF_ERROR(StageFile(parameters, new_parameters, output.controllers_yaml));
  if (replace) fs::create_hard_link(description, previous);
  fs::rename(new_description, description);
  std::error_code error;
  fs::rename(new_parameters, parameters, error);
  if (!error) return absl::OkStatus();

  std::error_code rollback;
  if (replace)
    fs::rename(previous, description, rollback);
  else
    fs::remove(description, rollback);
  if (rollback) {
    std::move(cleanup).Cancel();
    return absl::InternalError(
        "Cannot publish controllers.yaml or restore robot.urdf. "
        "Retained staging directory: " +
        staging.string());
  }
  return absl::InternalError("Cannot publish controllers.yaml: " + error.message());
}

absl::Status Generate(int argc, char** argv) {
  if (argc < 4)
    return absl::InvalidArgumentError(
        "Usage: map_joint_control PRESET MODEL.urdf OUTPUT_DIR [BOARD=VENDOR_PLUGIN ...]");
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
  return WriteArtifacts(argv[3], argv[1], argv[2], output);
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
