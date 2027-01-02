#include "robot/action/position_command_gate.h"

#include <algorithm>
#include <cmath>

namespace robot::action {

PositionCommandGate::PositionCommandGate(std::size_t joints,
                                         std::chrono::milliseconds timeout,
                                         uint64_t first_token,
                                         std::size_t history)
    : targets_(joints),
      timeout_(timeout),
      token_(first_token - 1),
      accepted_(token_),
      issued_(history) {
  if (!joints || !first_token || !history || timeout.count() <= 0) state_ = State::kInvalid;
}

void PositionCommandGate::Expire(Clock::time_point now) {
  if (state_ == State::kActive && now >= deadline_) state_ = State::kExpired;
}

PositionCommandGate::State PositionCommandGate::Update(Clock::time_point now) {
  Expire(now);
  if (state_ == State::kWaiting || state_ == State::kActive) {
    if (++token_ == 0) return state_ = State::kInvalid;
    issued_[token_ % issued_.size()] = now;
  }
  return state_;
}

bool PositionCommandGate::Submit(std::string_view source,
                                 const PositionCommand& command,
                                 Clock::time_point now) {
  Expire(now);
  if (state_ != State::kWaiting && state_ != State::kActive) return false;
  if (source.empty() || (!owner_.empty() && owner_ != source)) return false;
  const auto token = command.token();
  if (token <= accepted_ || token > token_ || token_ - token >= issued_.size()) return false;
  const auto issued = issued_[token % issued_.size()];
  if (issued > now || now - issued >= timeout_) return false;
  const auto& positions = command.positions_rad();
  if (static_cast<std::size_t>(positions.size()) != targets_.size() ||
      !std::all_of(positions.begin(), positions.end(), [](double p) { return std::isfinite(p); })) {
    if (state_ == State::kActive) state_ = State::kInvalid;
    return false;
  }
  if (owner_.empty()) owner_ = source;
  accepted_ = token;
  deadline_ = issued + timeout_;
  std::copy(positions.begin(), positions.end(), targets_.begin());
  state_ = State::kActive;
  return true;
}

}  // namespace robot::action
