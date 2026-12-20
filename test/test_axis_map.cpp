#include <gtest/gtest.h>
#include "rabcl/utils/axis_map.hpp"

namespace rabcl
{

static_assert(AxisMap{{0, 1, 2}, {1.0f, 1.0f, 1.0f}}.IsValid(),
    "identity must be valid at compile time");

TEST(AxisMapApply, PermutesAndSigns)
{
  const AxisMap map = {{1, 0, 2}, {-1.0f, 1.0f, 1.0f}};
  const float in[3] = {1.0f, 2.0f, 3.0f};
  float out[3] = {};
  map.Apply(in, out);
  EXPECT_FLOAT_EQ(out[0], -2.0f);
  EXPECT_FLOAT_EQ(out[1], 1.0f);
  EXPECT_FLOAT_EQ(out[2], 3.0f);
}

TEST(AxisMapIsValid, Identity)
{
  EXPECT_TRUE((AxisMap{{0, 1, 2}, {1.0f, 1.0f, 1.0f}}.IsValid()));
}

TEST(AxisMapIsValid, OneFlipIsMirror)
{
  EXPECT_FALSE((AxisMap{{0, 1, 2}, {-1.0f, 1.0f, 1.0f}}.IsValid()));
}

TEST(AxisMapIsValid, TwoFlips)
{
  EXPECT_TRUE((AxisMap{{0, 1, 2}, {-1.0f, -1.0f, 1.0f}}.IsValid()));
}

TEST(AxisMapIsValid, SwapOnlyIsMirror)
{
  EXPECT_FALSE((AxisMap{{1, 0, 2}, {1.0f, 1.0f, 1.0f}}.IsValid()));
}

TEST(AxisMapIsValid, SwapAndFlip)
{
  EXPECT_TRUE((AxisMap{{1, 0, 2}, {-1.0f, 1.0f, 1.0f}}.IsValid()));
}

TEST(AxisMapIsValid, Cyclic)
{
  EXPECT_TRUE((AxisMap{{1, 2, 0}, {1.0f, 1.0f, 1.0f}}.IsValid()));
  EXPECT_TRUE((AxisMap{{2, 0, 1}, {1.0f, 1.0f, 1.0f}}.IsValid()));
}

TEST(AxisMapIsValid, DuplicateIndex)
{
  EXPECT_FALSE((AxisMap{{0, 0, 2}, {1.0f, 1.0f, 1.0f}}.IsValid()));
}

TEST(AxisMapIsValid, IndexOutOfRange)
{
  EXPECT_FALSE((AxisMap{{0, 1, 3}, {1.0f, 1.0f, 1.0f}}.IsValid()));
  EXPECT_FALSE((AxisMap{{-1, 1, 2}, {1.0f, 1.0f, 1.0f}}.IsValid()));
}

TEST(AxisMapIsValid, SignNotUnit)
{
  EXPECT_FALSE((AxisMap{{0, 1, 2}, {1.0f, 0.5f, 1.0f}}.IsValid()));
  EXPECT_FALSE((AxisMap{{0, 1, 2}, {1.0f, 0.0f, 1.0f}}.IsValid()));
}

}  // namespace rabcl
