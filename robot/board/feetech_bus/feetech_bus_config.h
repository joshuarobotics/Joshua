#pragma once

#include "absl/status/status.h"
#include "robot/board/proto/board.pb.h"

namespace robot::board {

absl::Status ValidateFeetechServoConfig(const Board& board, const Channel& channel);
absl::Status ValidateFeetechBusConfig(const Board& config);

}  // namespace robot::board
