#include "robot/comm/serial/serial_device_identity.h"

#include <sys/stat.h>

#include <cerrno>
#include <cstdint>
#include <filesystem>
#include <system_error>

#include "absl/status/status.h"

namespace robot::comm {
namespace {

namespace fs = std::filesystem;

absl::StatusOr<std::string> MissingDeviceKey(fs::path path) {
  constexpr int kMaxSymlinks = 40;
  std::error_code error;
  for (int links = 0; links <= kMaxSymlinks; ++links) {
    auto prefix = path;
    auto status = fs::symlink_status(prefix, error);
    while (status.type() == fs::file_type::not_found && prefix.has_relative_path()) {
      prefix = prefix.parent_path();
      status = fs::symlink_status(prefix, error);
    }
    if (error) break;
    if (!fs::is_symlink(status)) return "path:" + path.string();
    auto target = fs::read_symlink(prefix, error);
    if (error) break;
    if (prefix != path) target /= path.lexically_relative(prefix);
    path = fs::weakly_canonical(prefix.parent_path() / target, error);
    if (error) break;
  }
  return absl::UnavailableError("Cannot resolve missing serial port '" + path.string() +
                                "': " + (error ? error.message() : "too many symbolic links"));
}

}  // namespace

absl::StatusOr<SerialDeviceIdentity> ResolveSerialDeviceIdentity(const std::string& port) {
  if (port.empty() || port.find('\0') != std::string::npos)
    return absl::InvalidArgumentError("Serial port must be a nonempty path without NUL bytes.");
  std::error_code error;
  const auto absolute = std::filesystem::absolute(port, error);
  if (error)
    return absl::UnavailableError("Cannot resolve serial port '" + port + "': " + error.message());
  const auto path = std::filesystem::weakly_canonical(absolute, error);
  if (error)
    return absl::UnavailableError("Cannot resolve serial port '" + port + "': " + error.message());

  struct stat device {};
  if (stat(path.c_str(), &device) == 0) {
    // st_rdev identifies the same character device even through different device
    // nodes or mount aliases. Other files use filesystem/inode identity.
    const auto key = S_ISCHR(device.st_mode)
                         ? "character:" + std::to_string(static_cast<uintmax_t>(device.st_rdev))
                         : "inode:" + std::to_string(static_cast<uintmax_t>(device.st_dev)) + ":" +
                               std::to_string(static_cast<uintmax_t>(device.st_ino));
    return SerialDeviceIdentity{path.string(), key};
  }
  const int stat_error = errno;
  if (stat_error != ENOENT)
    return absl::UnavailableError("Cannot identify serial port '" + port + "': " +
                                  std::error_code(stat_error, std::generic_category()).message());
  auto key = MissingDeviceKey(path);
  if (!key.ok()) return key.status();
  return SerialDeviceIdentity{path.string(), *key};
}

}  // namespace robot::comm
