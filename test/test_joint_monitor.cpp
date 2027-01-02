#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "rabcl/monitor/joint_monitor.hpp"
#include "rabcl/utils/joint.hpp"

namespace rabcl
{
namespace
{
constexpr int64_t TIMEOUT_US = 200000;
constexpr int64_t START_US = 7200000000;  // 起動から 2 時間。32 bit では表せない時刻

// 止める条件が全部ある関節（脚のような）
JointMonitorConfig Limited()
{
  JointMonitorConfig config = {};
  config.timeout_us = TIMEOUT_US;
  config.trip_effort = 4.0f;
  config.trip_temperature = 80.0f;
  config.trip_on_fault = true;
  return config;
}

MotorState Enabled(float effort = 0.0f, float temperature = 30.0f)
{
  MotorState state;
  state.effort = effort;
  state.temperature = temperature;
  state.error = 1;
  state.enabled = true;
  return state;
}

MotorState Disabled(float effort = 0.0f, float temperature = 30.0f)
{
  MotorState state = Enabled(effort, temperature);
  state.error = 0;
  state.enabled = false;
  return state;
}

MotorState Fault()
{
  MotorState state = Disabled();
  state.error = 8;
  state.fault = true;
  return state;
}

bool Trips(const MotorState & state)
{
  JointMonitor monitor(Limited());
  monitor.OnFeedback(state, START_US);
  return monitor.GetStatus().tripped;
}
}  // namespace

TEST(JointMonitor, KeepsLastFeedback)
{
  JointMonitor monitor(Limited());
  MotorState state = Enabled(1.5f, 42.0f);
  state.position = 0.7f;
  state.velocity = -2.0f;
  monitor.OnFeedback(state, START_US);
  EXPECT_EQ(monitor.GetStatus().state.position, 0.7f);
  EXPECT_EQ(monitor.GetStatus().state.velocity, -2.0f);
  EXPECT_EQ(monitor.GetStatus().state.effort, 1.5f);
  EXPECT_EQ(monitor.GetStatus().state.temperature, 42.0f);
  EXPECT_EQ(monitor.GetStatus().state.error, 1);
  EXPECT_TRUE(monitor.GetStatus().state.enabled);
}

TEST(JointMonitor, TimeoutBoundary)
{
  JointMonitor monitor(Limited());
  monitor.OnFeedback(Enabled(), START_US);
  monitor.CheckTimeout(START_US + TIMEOUT_US);
  EXPECT_FALSE(monitor.GetStatus().stale);
  EXPECT_TRUE(monitor.GetStatus().state.enabled);
  monitor.CheckTimeout(START_US + TIMEOUT_US + 1);
  EXPECT_TRUE(monitor.GetStatus().stale);
  EXPECT_FALSE(monitor.GetStatus().state.enabled);
}

// 途絶は最初の 1 枚からではなく、最後の 1 枚から数える
TEST(JointMonitor, StaysFreshWhileReceiving)
{
  JointMonitor monitor(Limited());
  for (int i = 0; i < 10; ++i) {
    const int64_t now_us = START_US + i * 100000;
    monitor.CheckTimeout(now_us);
    EXPECT_FALSE(monitor.GetStatus().stale) << i;
    monitor.OnFeedback(Enabled(), now_us);
  }
}

// 途絶は、次のフィードバックで解ける
TEST(JointMonitor, FeedbackClearsStale)
{
  JointMonitor monitor(Limited());
  monitor.OnFeedback(Enabled(), START_US);
  monitor.CheckTimeout(START_US + TIMEOUT_US + 1);
  ASSERT_TRUE(monitor.GetStatus().stale);
  const int64_t resumed_us = START_US + 1000000;
  monitor.OnFeedback(Enabled(), resumed_us);
  EXPECT_FALSE(monitor.GetStatus().stale);
  monitor.CheckTimeout(resumed_us + TIMEOUT_US);
  EXPECT_FALSE(monitor.GetStatus().stale);
}

TEST(JointMonitor, FreshCountRestarts)
{
  JointMonitor monitor(Limited());
  int64_t now_us = START_US;
  for (uint32_t i = 1; i <= 5; ++i) {
    now_us += 1000;
    monitor.OnFeedback(Enabled(), now_us);
    EXPECT_EQ(monitor.GetStatus().fresh_count, i);
  }
  now_us += TIMEOUT_US + 1;
  monitor.CheckTimeout(now_us);
  monitor.OnFeedback(Enabled(), now_us);
  EXPECT_EQ(monitor.GetStatus().fresh_count, 1u);
  monitor.OnFeedback(Enabled(), now_us + 1000);
  EXPECT_EQ(monitor.GetStatus().fresh_count, 2u);
  EXPECT_EQ(monitor.GetStatus().rx_count, 7u);
}

TEST(JointMonitor, EnableEdgeStaysUntilCleared)
{
  JointMonitor monitor(Limited());
  monitor.OnFeedback(Disabled(), START_US);
  EXPECT_FALSE(monitor.GetStatus().enable_edge);
  monitor.OnFeedback(Enabled(), START_US + 1000);
  EXPECT_TRUE(monitor.GetStatus().enable_edge);
  monitor.OnFeedback(Enabled(), START_US + 2000);
  EXPECT_TRUE(monitor.GetStatus().enable_edge);
  monitor.ClearEnableEdge();
  EXPECT_FALSE(monitor.GetStatus().enable_edge);
  monitor.OnFeedback(Enabled(), START_US + 3000);
  EXPECT_FALSE(monitor.GetStatus().enable_edge);
}

// 電源が落ちて戻ったとき、戻った最初の 1 枚からイネーブル済みでも、切 → 入になる
TEST(JointMonitor, EdgeAfterPowerReturns)
{
  JointMonitor monitor(Limited());
  monitor.OnFeedback(Enabled(), START_US);
  monitor.ClearEnableEdge();
  monitor.CheckTimeout(START_US + TIMEOUT_US + 1);
  EXPECT_FALSE(monitor.GetStatus().enable_edge);
  monitor.OnFeedback(Enabled(), START_US + 1000000);
  EXPECT_TRUE(monitor.GetStatus().enable_edge);
}

TEST(JointMonitor, TripsOnEffortTemperatureFault)
{
  EXPECT_FALSE(Trips(Enabled(4.0f)));
  EXPECT_TRUE(Trips(Enabled(4.01f)));
  EXPECT_FALSE(Trips(Enabled(-4.0f)));
  EXPECT_TRUE(Trips(Enabled(-4.01f)));
  EXPECT_FALSE(Trips(Enabled(0.0f, 80.0f)));
  EXPECT_TRUE(Trips(Enabled(0.0f, 80.1f)));
  // トルクと温度は、イネーブル中だけ見る。異常はいつでも見る
  EXPECT_FALSE(Trips(Disabled(5.0f, 90.0f)));
  EXPECT_TRUE(Trips(Fault()));
}

TEST(JointMonitor, NoLimitsOnlyRecords)
{
  JointMonitorConfig config = {};
  config.timeout_us = TIMEOUT_US;
  JointMonitor monitor(config);
  monitor.OnFeedback(Enabled(100.0f, 200.0f), START_US);
  EXPECT_FALSE(monitor.GetStatus().tripped);
  monitor.OnFeedback(Fault(), START_US + 1000);
  EXPECT_FALSE(monitor.GetStatus().tripped);
  EXPECT_TRUE(monitor.GetStatus().state.fault);
  EXPECT_EQ(monitor.GetStatus().state.error, 8);
}

TEST(JointMonitor, StaysTrippedAfterPowerCycle)
{
  JointMonitor monitor(Limited());
  monitor.OnFeedback(Enabled(5.0f), START_US);
  ASSERT_TRUE(monitor.GetStatus().tripped);
  monitor.CheckTimeout(START_US + TIMEOUT_US + 1);
  EXPECT_TRUE(monitor.GetStatus().tripped);
  monitor.OnFeedback(Disabled(), START_US + 1000000);
  monitor.OnFeedback(Enabled(), START_US + 1001000);
  monitor.ClearEnableEdge();
  EXPECT_TRUE(monitor.GetStatus().tripped);
}

TEST(JointMonitor, NeverReceivedIsNotStale)
{
  JointMonitor monitor(Limited());
  monitor.CheckTimeout(START_US);
  EXPECT_FALSE(monitor.GetStatus().stale);
  EXPECT_EQ(monitor.GetStatus().rx_count, 0u);
  // 最初の 1 枚は、途絶からの復帰ではなく、1 枚目として数える
  monitor.OnFeedback(Enabled(), START_US + 1000);
  EXPECT_EQ(monitor.GetStatus().fresh_count, 1u);
  EXPECT_TRUE(monitor.GetStatus().enable_edge);
}

TEST(JointMonitor, IsValidChecksConfig)
{
  const auto valid = [](void (* change)(JointMonitorConfig &)) {
      JointMonitorConfig config = Limited();
      change(config);
      return JointMonitor(config).IsValid();
    };
  EXPECT_TRUE(valid([](JointMonitorConfig &) {}));
  EXPECT_FALSE(valid([](JointMonitorConfig & c) {c.timeout_us = 0;}));
  EXPECT_FALSE(valid([](JointMonitorConfig & c) {c.trip_effort = NAN;}));
  EXPECT_FALSE(valid([](JointMonitorConfig & c) {c.trip_temperature = NAN;}));
  EXPECT_TRUE(valid([](JointMonitorConfig & c) {c.trip_effort = 0.0f;}));
}
}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
