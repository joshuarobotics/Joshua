#pragma once

#include <chrono>
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include "absl/status/status.h"
#include "robot/action/interfaces/actuator_interface.h"
#include "robot/action/proto/action.pb.h"
#include "robot/action/proto/action_packet.pb.h"
#include "robot/board/interfaces/board_interface.h"
#include "robot/board/proto/board.pb.h"

namespace robot::action {

class PositionGroup {
 public:
  using Clock = std::chrono::steady_clock;
  struct Binding {
    Actuator actuator;
    double mock_initial_rad = 0;
  };
  enum class State { kClosed, kInactive, kActive, kFaulted, kRestartRequired };

  PositionGroup(board::Board board,
                std::vector<Binding> bindings,
                Clock::duration period,
                Clock::time_point (*now)() = Clock::now);
  ~PositionGroup();
  PositionGroup(const PositionGroup&) = delete;
  PositionGroup& operator=(const PositionGroup&) = delete;

  absl::Status Open();
  absl::Status Arm();
  absl::Status Read();
  absl::Status Write(const std::vector<double>& positions_rad);
  absl::Status Inhibit(const absl::Status& cause);
  absl::Status Disarm();
  absl::Status Close();

  State state() const {
    return state_;
  }
  const std::vector<double>& positions_rad() const {
    return positions_rad_;
  }

 private:
  struct Joint {
    Binding binding;
    std::unique_ptr<ActuatorInterface> motor;
    ActionPacket target;
    double sample = 0;
  };

  absl::Status Initialize();
  absl::Status Fault(const absl::Status& cause, bool restart = false);

  board::Board config_;
  std::shared_ptr<board::BoardInterface> board_;
  std::vector<Joint> joints_;
  std::vector<double> positions_rad_;
  Clock::duration period_;
  Clock::time_point (*now_)();
  std::optional<Clock::time_point> deadline_;
  State state_ = State::kClosed;
  std::size_t enabled_ = 0;
};

}  // namespace robot::action
