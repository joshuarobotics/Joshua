#include "robot/board/feetech_bus/feetech_bus_config.h"

#include <cstdint>
#include <set>

#include "absl/strings/str_cat.h"
#include "robot/board/feetech_bus/feetech_protocol.h"

namespace robot::board {

absl::Status ValidateFeetechBusConfig(const robot::board::Board& config) {
  if (config.protocol() != BOARD_PROTOCOL_UNSPECIFIED) {
    return absl::InvalidArgumentError("FEETECH_BUS does not speak JoshuaWire.");
  }
  if (config.board_type() != robot::board::BoardType::FEETECH_BUS) {
    return absl::InvalidArgumentError(
        absl::StrCat("Board '", config.name(), "' is not a FEETECH_BUS board."));
  }
  if (config.comm().comm_type() != robot::comm::CommType::SERIAL ||
      !config.comm().has_serial_config()) {
    return absl::InvalidArgumentError(
        absl::StrCat("FEETECH_BUS board '", config.name(), "' requires SERIAL comm config."));
  }
  if (config.comm().transport_type() != robot::comm::TransportType::MESSAGE) {
    return absl::InvalidArgumentError(
        absl::StrCat("FEETECH_BUS board '", config.name(), "' requires MESSAGE transport."));
  }
  if (config.comm().serial_config().message_adapter() != robot::comm::CALLER_SIZED) {
    return absl::InvalidArgumentError(
        absl::StrCat("FEETECH_BUS board '", config.name(), "' requires CALLER_SIZED messages."));
  }
  if (config.channels_size() == 0) {
    return absl::InvalidArgumentError(
        absl::StrCat("FEETECH_BUS board '", config.name(), "' declares no channels."));
  }
  std::set<uint32_t> seen_servo_ids;
  for (const auto& channel : config.channels()) {
    if (channel.drive() != robot::board::DriveInterface::SERVO_BUS_UART) {
      return absl::InvalidArgumentError(absl::StrCat("FEETECH_BUS board '",
                                                     config.name(),
                                                     "' channel ",
                                                     channel.index(),
                                                     " must use the SERVO_BUS_UART drive."));
    }
    if (!feetech::IsValidServoId(channel.servo_bus().servo_id())) {
      return absl::InvalidArgumentError(absl::StrCat("FEETECH_BUS board '",
                                                     config.name(),
                                                     "' channel ",
                                                     channel.index(),
                                                     " requires servo_bus.servo_id in [1, 253]."));
    }
    if (!seen_servo_ids.insert(channel.servo_bus().servo_id()).second) {
      return absl::InvalidArgumentError(absl::StrCat("FEETECH_BUS board '",
                                                     config.name(),
                                                     "' declares servo_id ",
                                                     channel.servo_bus().servo_id(),
                                                     " more than once."));
    }
  }
  return absl::OkStatus();
}

}  // namespace robot::board
