#include "robot/action/motors/position_units.h"

#include <limits>

#include "gtest/gtest.h"

namespace robot::action {
namespace {

constexpr double kPi = 3.14159265358979323846;

TEST(PositionUnitsTest, ConvertsQuarterTurnsInBothDirections) {
  EXPECT_DOUBLE_EQ(kDegrees.ToRadians(90), kPi / 2);
  EXPECT_DOUBLE_EQ(kDegrees.FromRadians(kPi / 2), 90);
  EXPECT_DOUBLE_EQ(kSts3215Ticks.ToRadians(1024), kPi / 2);
  EXPECT_DOUBLE_EQ(kSts3215Ticks.FromRadians(kPi / 2), 1024);
}

TEST(PositionUnitsTest, PreservesSignedFractionalAndMultiTurnPositions) {
  EXPECT_DOUBLE_EQ(kDegrees.FromRadians(-kPi / 8), -22.5);
  EXPECT_DOUBLE_EQ(kDegrees.ToRadians(720), 4 * kPi);
  EXPECT_DOUBLE_EQ(kSts3215Ticks.ToRadians(-0.5), -kPi / 4096);
  EXPECT_DOUBLE_EQ(kSts3215Ticks.FromRadians(3 * kPi), 6144);
}

TEST(PositionUnitsTest, Sts3215SingleTurnRangeIsSeparateFromConversion) {
  EXPECT_TRUE(IsSts3215SingleTurnPosition(0));
  EXPECT_TRUE(IsSts3215SingleTurnPosition(4095));
  EXPECT_FALSE(IsSts3215SingleTurnPosition(-1));
  EXPECT_FALSE(IsSts3215SingleTurnPosition(4096));
  EXPECT_FALSE(IsSts3215SingleTurnPosition(std::numeric_limits<double>::quiet_NaN()));
}

}  // namespace
}  // namespace robot::action
