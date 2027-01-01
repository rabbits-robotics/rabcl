#include "rabcl/utils/duration_meter.hpp"

#include <cstdint>

#include <gtest/gtest.h>

namespace rabcl
{
namespace
{

TEST(DurationMeter, EmptyIsZero)
{
  DurationMeter meter;
  const DurationStats stats = meter.Take();
  EXPECT_EQ(stats.count, 0u);
  EXPECT_EQ(stats.mean_us, 0u);
  EXPECT_EQ(stats.max_us, 0u);
}

TEST(DurationMeter, CountsMeanAndMax)
{
  DurationMeter meter;
  meter.Add(1000, 1010);
  meter.Add(2000, 2050);
  meter.Add(3000, 3030);
  const DurationStats stats = meter.Take();
  EXPECT_EQ(stats.count, 3u);
  EXPECT_EQ(stats.mean_us, 30u);
  EXPECT_EQ(stats.max_us, 50u);
}

// 前の区間の長い 1 回が、次の区間の最大と平均に残らない
TEST(DurationMeter, TakeStartsOver)
{
  DurationMeter meter;
  meter.Add(0, 400);
  EXPECT_EQ(meter.Take().max_us, 400u);
  meter.Add(1000, 1020);
  const DurationStats stats = meter.Take();
  EXPECT_EQ(stats.count, 1u);
  EXPECT_EQ(stats.mean_us, 20u);
  EXPECT_EQ(stats.max_us, 20u);
}

TEST(DurationMeter, IgnoresEndBeforeStart)
{
  DurationMeter meter;
  meter.Add(100, 90);
  meter.Add(100, 105);
  const DurationStats stats = meter.Take();
  EXPECT_EQ(stats.count, 1u);
  EXPECT_EQ(stats.max_us, 5u);
}

// 起動から長くたった時刻でも、差だけを見る
TEST(DurationMeter, WorksWithLargeTimestamps)
{
  const int64_t start = 10000000000;  // 約 2.8 時間
  DurationMeter meter;
  meter.Add(start, start + 12);
  EXPECT_EQ(meter.Take().max_us, 12u);
}

// 合計が 32 bit を超えても、平均が壊れない
TEST(DurationMeter, SumDoesNotOverflow)
{
  DurationMeter meter;
  for (int i = 0; i < 3; ++i) {
    meter.Add(0, 2000000000);
  }
  EXPECT_EQ(meter.Take().mean_us, 2000000000u);
}

}  // namespace
}  // namespace rabcl
