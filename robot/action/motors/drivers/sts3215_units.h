#pragma once

namespace robot::action {

inline constexpr double kSts3215TicksPerRadian = 4096.0 / (2.0 * 3.14159265358979323846);

constexpr bool IsSts3215SingleTurnPosition(double ticks) {
  return 0 <= ticks && ticks <= 4095;
}

constexpr double Sts3215TicksToRadians(double ticks) {
  return ticks / kSts3215TicksPerRadian;
}

constexpr double Sts3215RadiansToTicks(double radians) {
  return radians * kSts3215TicksPerRadian;
}

}  // namespace robot::action
