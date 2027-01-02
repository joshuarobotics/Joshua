#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "robot/action/proto/action_packet.pb.h"

namespace robot::action {

class PositionCommandGate {
 public:
  using Clock = std::chrono::steady_clock;
  enum class State { kWaiting, kActive, kExpired, kInvalid };

  PositionCommandGate(std::size_t joints,
                      std::chrono::milliseconds timeout,
                      uint64_t first_token,
                      std::size_t history);

  State Update(Clock::time_point now);
  bool Submit(std::string_view source, const PositionCommand& command, Clock::time_point now);

  uint64_t token() const {
    return token_;
  }
  const std::vector<double>& targets() const {
    return targets_;
  }

 private:
  void Expire(Clock::time_point now);

  State state_ = State::kWaiting;
  std::vector<double> targets_;
  std::chrono::milliseconds timeout_;
  uint64_t token_;
  uint64_t accepted_;
  std::vector<Clock::time_point> issued_;
  Clock::time_point deadline_;
  std::string owner_;
};

}  // namespace robot::action
