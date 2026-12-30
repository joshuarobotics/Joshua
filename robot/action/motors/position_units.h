#pragma once

namespace robot::action {

template <unsigned UnitsPerRevolution>
struct RotaryPositionScale {
  static_assert(UnitsPerRevolution > 0);

  constexpr double ToRadians(double native) const {
    return native / kUnitsPerRadian;
  }

  constexpr double FromRadians(double radians) const {
    return radians * kUnitsPerRadian;
  }

  constexpr bool IsWithinLimits(double position,
                                double native_lower,
                                double native_upper,
                                bool in_radians) const {
    if (in_radians)
      return ToRadians(native_lower) <= position && position <= ToRadians(native_upper);
    return native_lower <= position && position <= native_upper;
  }

 private:
  static constexpr double kUnitsPerRadian = UnitsPerRevolution / (2.0 * 3.14159265358979323846);
};

inline constexpr RotaryPositionScale<360> kDegrees{};
inline constexpr RotaryPositionScale<4096> kSts3215Ticks{};

constexpr bool IsSts3215SingleTurnPosition(double ticks) {
  return 0 <= ticks && ticks <= 4095;
}

}  // namespace robot::action
