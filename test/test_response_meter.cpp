#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rabcl/utils/response_meter.hpp"

namespace rabcl
{

class ResponseMeterTest : public ::testing::Test
{
protected:
  static constexpr double DT = 0.01;
  static constexpr double MOVE_TIME = 0.8;
  static constexpr double HOLD_TIME = 1.0;

  // 幅 ±0.01、遅れを測るのは 0.3 s 以上動かしたとき、最後の値は終わりの 0.2 s の平均
  ResponseMeter meter_{ResponseMeterConfig{0.01f, 0.3f, 0.2f}};

  // 目標を rate で move_time の間動かして止める。実際の値は、時定数 tau の 1 次遅れ。向きは sign
  void FeedFirstOrder(
    float sign, double tau, double rate = 1.0, double move_time = MOVE_TIME,
    bool with_target = true)
  {
    meter_.Begin(sign);
    double target = 0.0;
    double actual = 0.0;
    const int n_move = static_cast<int>(std::lround(move_time / DT));
    const int n_hold = static_cast<int>(std::lround(HOLD_TIME / DT));
    const int substeps = 100;  // 1 次遅れは、標本の周期より細かく進める（粗いと、遅れが時定数からずれる）
    const double h = DT / substeps;
    for (int i = 0; i < n_move + n_hold; ++i) {
      const bool moving = i < n_move;
      for (int k = 0; k < substeps; ++k) {
        if (moving) {
          target += rate * h;
        }
        actual += (target - actual) * h / tau;
      }
      meter_.Add(
        100.0 + i * DT,
        with_target ? static_cast<float>(sign * target) : std::numeric_limits<float>::quiet_NaN(),
        static_cast<float>(sign * actual), moving);
    }
  }

  // 0.8 s 動かして 1.0 で止めたあと、実際の値が 1 − amp × exp(−t / decay) × cos(2π t / period) で動く
  // （decay が 0 以下なら、減らない）。向きは sign
  void FeedRinging(float sign, double amp, double decay, double period)
  {
    meter_.Begin(sign);
    const int n_move = 80;
    for (int i = 0; i < n_move; ++i) {
      const float target = static_cast<float>(sign * (i + 1) * DT);
      const float actual = static_cast<float>(sign * ((i + 1) * DT - amp));
      meter_.Add(i * DT, target, actual, true);
    }
    for (int i = 0; i < 100; ++i) {
      const double t = i * DT;
      const double envelope = decay > 0.0 ? std::exp(-t / decay) : 1.0;
      const double actual = 0.8 - amp * envelope * std::cos(2.0 * M_PI * t / period);
      meter_.Add(0.8 + t, static_cast<float>(sign * 0.8), static_cast<float>(sign * actual), false);
    }
  }
};

// 遅れ 0.1 s の 1 次遅れ: 動かしている間の遅れは 0.1 s × 速さ。行き過ぎない
TEST_F(ResponseMeterTest, FirstOrderLag)
{
  FeedFirstOrder(1.0f, 0.1);
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.valid);
  ASSERT_TRUE(r.lag_valid);
  EXPECT_NEAR(r.lag, 0.1f, 0.005f);
  EXPECT_NEAR(r.final_value, 0.8f, 1e-3f);
  EXPECT_NEAR(r.residual, 0.09f, 0.01f);  // 止めた最初の標本（1 周期分だけ近づいている）
  EXPECT_LE(r.overshoot, 0.0f);
  EXPECT_TRUE(r.settled);
  EXPECT_NEAR(r.settle_time, 0.22f, 0.03f);  // 0.1 × ln(0.1 / 0.01) = 0.23
  EXPECT_EQ(r.swings, 0);
}

TEST_F(ResponseMeterTest, LagScalesWithRate)
{
  FeedFirstOrder(1.0f, 0.15, 2.0);
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.lag_valid);
  EXPECT_NEAR(r.lag, 0.3f, 0.015f);
}

// 負の向きに動かしても、向きをそろえた値（正）で返す
TEST_F(ResponseMeterTest, NegativeDirectionGivesSameNumbers)
{
  FeedFirstOrder(-1.0f, 0.1);
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.valid);
  ASSERT_TRUE(r.lag_valid);
  EXPECT_NEAR(r.lag, 0.1f, 0.005f);
  EXPECT_NEAR(r.final_value, -0.8f, 1e-3f);
  EXPECT_NEAR(r.residual, 0.09f, 0.01f);
  EXPECT_LE(r.overshoot, 0.0f);
  EXPECT_EQ(r.swings, 0);
}

// 行き過ぎて揺れ戻る応答: 行き過ぎの大きさと時刻、収まる時間、幅の外へ出た回数
TEST_F(ResponseMeterTest, RingingResponse)
{
  FeedRinging(1.0f, 0.1, 0.15, 0.2);
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.valid);
  EXPECT_NEAR(r.final_value, 0.8f, 1e-3f);
  EXPECT_NEAR(r.residual, 0.1f, 2e-3f);
  EXPECT_NEAR(r.overshoot, 0.052f, 2e-3f);     // t = 0.09 s で 0.0522
  EXPECT_NEAR(r.overshoot_time, 0.09f, 0.011f);
  EXPECT_TRUE(r.settled);
  EXPECT_NEAR(r.settle_time, 0.32f, 0.011f);   // 0.31 s まで幅の外、0.32 s から中
  EXPECT_EQ(r.swings, 3);                      // 0.1 s で上、0.2 s で下、0.3 s で上
  ASSERT_TRUE(r.lag_valid);
  EXPECT_NEAR(r.lag, 0.1f, 1e-3f);
}

TEST_F(ResponseMeterTest, RingingResponseNegativeDirection)
{
  FeedRinging(-1.0f, 0.1, 0.15, 0.2);
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.valid);
  EXPECT_NEAR(r.final_value, -0.8f, 1e-3f);
  EXPECT_NEAR(r.overshoot, 0.052f, 2e-3f);
  EXPECT_NEAR(r.settle_time, 0.32f, 0.011f);
  EXPECT_EQ(r.swings, 3);
}

// 揺れが減らない応答は「収まらず」
TEST_F(ResponseMeterTest, SustainedOscillationNeverSettles)
{
  FeedRinging(1.0f, 0.05, 0.0, 0.2);
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.valid);
  EXPECT_FALSE(r.settled);
  EXPECT_GE(r.swings, 8);
}

// 動かしている時間が短いと、遅れは測れない。行き過ぎと収まりは測る
TEST_F(ResponseMeterTest, ShortMoveGivesNoLag)
{
  FeedFirstOrder(1.0f, 0.05, 2.0, 0.15);
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.valid);
  EXPECT_FALSE(r.lag_valid);
  EXPECT_NEAR(r.final_value, 0.3f, 1e-3f);
  EXPECT_TRUE(r.settled);
}

// 目標の無い信号（IMU の向きなど）: 遅れは測れない。行き過ぎと収まりは測る
TEST_F(ResponseMeterTest, NoTargetGivesNoLag)
{
  FeedFirstOrder(1.0f, 0.1, 1.0, MOVE_TIME, false);
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.valid);
  EXPECT_FALSE(r.lag_valid);
  EXPECT_NEAR(r.final_value, 0.8f, 1e-3f);
  EXPECT_NEAR(r.settle_time, 0.22f, 0.03f);
}

TEST_F(ResponseMeterTest, NoHoldSamplesIsInvalid)
{
  EXPECT_FALSE(meter_.Result().valid);
  meter_.Begin(1.0f);
  for (int i = 0; i < 50; ++i) {
    meter_.Add(i * DT, static_cast<float>(i * DT), static_cast<float>(i * DT), true);
  }
  const ResponseResult r = meter_.Result();
  EXPECT_FALSE(r.valid);
  EXPECT_TRUE(r.lag_valid);
  EXPECT_NEAR(r.lag, 0.0f, 1e-4f);
}

// 動かさない段（待つだけ）: 止めている間の標本だけでも、収まりを測れる
TEST_F(ResponseMeterTest, HoldOnlyIsMeasured)
{
  meter_.Begin(1.0f);
  for (int i = 0; i < 100; ++i) {
    meter_.Add(i * DT, 0.5f, 0.5f, false);
  }
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.valid);
  EXPECT_FALSE(r.lag_valid);
  EXPECT_NEAR(r.final_value, 0.5f, 1e-4f);
  EXPECT_NEAR(r.overshoot, 0.0f, 1e-4f);
  EXPECT_TRUE(r.settled);
  EXPECT_FLOAT_EQ(r.settle_time, 0.0f);
  EXPECT_EQ(r.swings, 0);
}

TEST_F(ResponseMeterTest, NonFiniteSamplesAreIgnored)
{
  meter_.Begin(1.0f);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (int i = 0; i < 100; ++i) {
    meter_.Add(i * DT, 0.5f, 0.5f, false);
    meter_.Add(i * DT, 0.5f, nan, false);
    meter_.Add(std::numeric_limits<double>::quiet_NaN(), 0.5f, 9.0f, false);
  }
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.valid);
  EXPECT_NEAR(r.final_value, 0.5f, 1e-4f);
  EXPECT_EQ(r.swings, 0);
}

TEST_F(ResponseMeterTest, BeginClearsPreviousStep)
{
  FeedRinging(1.0f, 0.1, 0.15, 0.2);
  FeedFirstOrder(1.0f, 0.1);
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.valid);
  EXPECT_LE(r.overshoot, 0.0f);
  EXPECT_EQ(r.swings, 0);
}

// 目標がところどころ欠けても（通信の取りこぼし）、残りで遅れを出す
TEST_F(ResponseMeterTest, LagToleratesFewMissingTargets)
{
  meter_.Begin(1.0f);
  for (int i = 0; i < 80; ++i) {
    const float target = static_cast<float>(i * DT);
    meter_.Add(
      i * DT, i % 10 == 5 ? std::numeric_limits<float>::quiet_NaN() : target, target - 0.1f, true);
  }
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.lag_valid);
  EXPECT_NEAR(r.lag, 0.1f, 1e-4f);
}

// 止める時間が、最後の値をとる長さ（0.2 s）より短い段: 止めている間の後ろ半分を最後の値にして、前半で行き過ぎを探す
TEST_F(ResponseMeterTest, ShortHoldStillFindsOvershoot)
{
  meter_.Begin(1.0f);
  for (int i = 0; i < 40; ++i) {
    meter_.Add(i * DT, static_cast<float>((i + 1) * DT), static_cast<float>((i + 1) * DT), true);
  }
  for (int i = 0; i < 16; ++i) {  // 0.15 s。0.02〜0.04 s だけ 0.05 行き過ぎている
    const float actual = i >= 2 && i <= 4 ? 0.45f : 0.4f;
    meter_.Add(0.4 + i * DT, 0.4f, actual, false);
  }
  const ResponseResult r = meter_.Result();
  ASSERT_TRUE(r.valid);
  EXPECT_NEAR(r.final_value, 0.4f, 1e-4f);
  EXPECT_NEAR(r.overshoot, 0.05f, 1e-4f);
  EXPECT_NEAR(r.overshoot_time, 0.02f, 1e-3f);
  EXPECT_EQ(r.swings, 1);
  EXPECT_TRUE(r.settled);
}

}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
