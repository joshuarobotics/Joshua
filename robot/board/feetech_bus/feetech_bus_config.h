#pragma once

#include "absl/status/status.h"
#include "robot/board/proto/board.pb.h"

namespace robot::board {

absl::Status ValidateServoBusChannelConfig(const Board& board, const Channel& channel);

absl::Status ValidateFeetechBusConfig(const Board& config);

absl::Status ValidateFeetechPositionHold(const Board& board);

}  // namespace robot::board
