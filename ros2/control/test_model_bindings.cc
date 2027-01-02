#include <iomanip>
#include <iostream>

#include "config/config_utils.h"
#include "config/proto/physical_layout.pb.h"
#include "config/validation.h"
#include "google/protobuf/text_format.h"

int main(int argc, char** argv) {
  if (argc != 3) return 2;
  const auto preset = config::config_util::LoadConfig(argv[1]);
  if (!preset.ok()) {
    std::cerr << preset.status();
    return 1;
  }
  config::PhysicalLayout layout;
  if (!google::protobuf::TextFormat::ParseFromString(argv[2], &layout)) return 2;
  const auto mapping = config::ValidateAndResolveJointMapping(*preset, layout);
  if (!mapping.ok()) {
    std::cerr << mapping.status();
    return 1;
  }
  std::cout << std::setprecision(17);
  for (const auto& joint : mapping->joints) {
    const auto& limits = joint.capabilities.position_limits;
    std::cout << config::ModelJointName(joint.actuator) << ' ' << joint.actuator.board_name() << ' '
              << joint.channel.index() << ' ' << limits.lower_rad << ' ' << limits.upper_rad
              << '\n';
  }
}
