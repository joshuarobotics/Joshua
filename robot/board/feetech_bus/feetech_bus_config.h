#pragma once

#include "absl/status/status.h"
#include "robot/board/proto/board.pb.h"

namespace robot::board {

absl::Status ValidateFeetechBusConfig(const Board& config);

}  // namespace robot::board
