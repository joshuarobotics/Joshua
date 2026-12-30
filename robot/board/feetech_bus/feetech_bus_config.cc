#include "robot/board/feetech_bus/feetech_bus_config.h"

#include <cstdint>
#include <limits>
#include <set>

#include "absl/strings/str_cat.h"
#include "robot/board/feetech_bus/feetech_protocol.h"
#include "robot/comm/factory/comm_config_validation.h"
#include "robot/comm/serial/serial_config_validation.h"

namespace robot::board {
namespace {

absl::Status ValidateFeetechServoConfig(const Board& board, const Channel& channel) {
  const auto& servo = channel.servo_bus();
  if (!feetech::IsValidServoId(servo.servo_id()))
    return absl::InvalidArgumentError(absl::StrCat("Feetech board '",
                                                   board.name(),
                                                   "' channel ",
                                                   channel.index(),
                                                   " requires servo_bus.servo_id in [1, 253]"));
  if (servo.move_time_ms() > std::numeric_limits<uint16_t>::max())
    return absl::InvalidArgumentError(
        absl::StrCat("Feetech board '",
                     board.name(),
                     "' channel ",
                     channel.index(),
                     " requires servo_bus.move_time_ms in [0, 65535]"));
  return absl::OkStatus();
}

}  // namespace

absl::Status ValidateFeetechBusConfig(const Board& config) {
  if (config.protocol() != BOARD_PROTOCOL_UNSPECIFIED) {
    return absl::InvalidArgumentError("FEETECH_BUS does not speak JoshuaWire.");
  }
  if (config.board_type() != robot::board::BoardType::FEETECH_BUS) {
    return absl::InvalidArgumentError(
        absl::StrCat("Board '", config.name(), "' is not a FEETECH_BUS board."));
  }
  auto serial = comm::ValidateSerialCommConfig(config.comm());
  if (serial.ok()) serial = comm::ValidateSerialConfig(config.comm().serial_config());
  if (!serial.ok())
    return absl::InvalidArgumentError(
        absl::StrCat("FEETECH_BUS board '", config.name(), "': ", serial.message()));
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
  std::set<uint32_t> seen_indices;
  std::set<uint32_t> seen_servo_ids;
  for (const auto& channel : config.channels()) {
    if (!seen_indices.insert(channel.index()).second)
      return absl::InvalidArgumentError(absl::StrCat("Board '",
                                                     config.name(),
                                                     "' declares channel index ",
                                                     channel.index(),
                                                     " more than once."));
    if (channel.drive() != robot::board::DriveInterface::SERVO_BUS_UART) {
      return absl::InvalidArgumentError(absl::StrCat("FEETECH_BUS board '",
                                                     config.name(),
                                                     "' channel ",
                                                     channel.index(),
                                                     " must use the SERVO_BUS_UART drive."));
    }
    const auto status = ValidateFeetechServoConfig(config, channel);
    if (!status.ok()) return status;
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
