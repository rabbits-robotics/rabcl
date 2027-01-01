#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rabcl/controller/angle_rate.hpp"
#include "rabcl/utils/utils.hpp"

namespace rabcl
{

class AngleRateTest : public ::testing::Test
{
protected:
  static constexpr float DT = 0.01f;

  // 時定数 0.03 s、上限 10 rad/s
  AngleRate rate_{AngleRateConfig{0.03f, 10.0f}};
  float angle_ = 0.0f;

  // 角度を step ずつ n 回進める
  void Advance(float step, int n)
  {
    for (int i = 0; i < n; ++i) {
      angle_ = Utils::WrapPi(angle_ + step);
      rate_.Update(angle_, DT);
    }
  }
};

TEST_F(AngleRateTest, FirstUpdateTakesNoDifference)
{
  EXPECT_FLOAT_EQ(rate_.Update(2.0f, DT), 0.0f);
  EXPECT_FLOAT_EQ(rate_.GetRate(), 0.0f);
}

// 一定の速さ（1 rad/s）で動く角度を入れると、その速さに寄る。時定数の 3 倍で 9 割
TEST_F(AngleRateTest, ConvergesToConstantRate)
{
  rate_.Update(angle_, DT);
  Advance(0.01f, 9);
  EXPECT_GT(rate_.GetRate(), 0.9f);
  EXPECT_LT(rate_.GetRate(), 1.0f);
  Advance(0.01f, 50);
  EXPECT_NEAR(rate_.GetRate(), 1.0f, 1e-3f);
}

// 指令が制御の周期と同期していないと、1 周期に 0 回 / 2 回の更新が混じる（平均は 1 rad/s）。±30 % に収まる
TEST_F(AngleRateTest, JitteredUpdatesStayNearMeanRate)
{
  rate_.Update(angle_, DT);
  Advance(0.01f, 50);
  const float steps[] = {0.0f, 0.02f, 0.01f, 0.01f, 0.01f, 0.0f, 0.02f, 0.01f, 0.0f, 0.02f};
  for (int cycle = 0; cycle < 5; ++cycle) {
    for (float step : steps) {
      Advance(step, 1);
      EXPECT_GT(rate_.GetRate(), 0.7f);
      EXPECT_LT(rate_.GetRate(), 1.3f);
    }
  }
}

TEST_F(AngleRateTest, DoesNotJumpAcrossPi)
{
  angle_ = 3.0f;
  rate_.Update(angle_, DT);
  for (int i = 0; i < 60; ++i) {  // 3.0 → π を越えて −2.68 まで
    Advance(0.01f, 1);
    EXPECT_GE(rate_.GetRate(), 0.0f);
    EXPECT_LE(rate_.GetRate(), 1.001f);
  }
  EXPECT_LT(angle_, 0.0f);
  EXPECT_NEAR(rate_.GetRate(), 1.0f, 1e-3f);
}

TEST_F(AngleRateTest, ReturnsToZeroWhenStopped)
{
  rate_.Update(angle_, DT);
  Advance(0.01f, 50);
  Advance(0.0f, 30);
  EXPECT_NEAR(rate_.GetRate(), 0.0f, 1e-3f);
}

TEST_F(AngleRateTest, NegativeRate)
{
  rate_.Update(angle_, DT);
  Advance(-0.02f, 60);
  EXPECT_NEAR(rate_.GetRate(), -2.0f, 1e-3f);
}

// 上限を超える入力が続いても、上限で止まる。止めたら、次の 1 回から下がり始める
TEST_F(AngleRateTest, LimitAppliesToFilteredValue)
{
  rate_.Update(angle_, DT);
  Advance(1.0f, 50);  // 100 rad/s
  EXPECT_FLOAT_EQ(rate_.GetRate(), 10.0f);
  Advance(0.0f, 1);
  EXPECT_NEAR(rate_.GetRate(), 7.5f, 1e-3f);  // 10 × (1 − 0.01 / 0.04)
  Advance(-1.0f, 50);
  EXPECT_FLOAT_EQ(rate_.GetRate(), -10.0f);
}

TEST_F(AngleRateTest, NonPositiveLimitDoesNotClamp)
{
  AngleRate rate(AngleRateConfig{0.03f, 0.0f});
  float angle = 0.0f;
  rate.Update(angle, DT);
  for (int i = 0; i < 100; ++i) {
    angle = Utils::WrapPi(angle + 1.0f);
    rate.Update(angle, DT);
  }
  EXPECT_NEAR(rate.GetRate(), 100.0f, 0.1f);
}

TEST_F(AngleRateTest, NonPositiveTauDoesNotSmooth)
{
  AngleRate rate(AngleRateConfig{0.0f, 10.0f});
  rate.Update(0.0f, DT);
  EXPECT_NEAR(rate.Update(0.01f, DT), 1.0f, 1e-4f);
  EXPECT_NEAR(rate.Update(0.01f, DT), 0.0f, 1e-4f);
}

// Reset のあとの 1 回は、離れた角度でも差分をとらない
TEST_F(AngleRateTest, ResetForgetsPreviousAngle)
{
  rate_.Update(angle_, DT);
  Advance(0.01f, 50);
  rate_.Reset();
  EXPECT_FLOAT_EQ(rate_.GetRate(), 0.0f);
  EXPECT_FLOAT_EQ(rate_.Update(2.0f, DT), 0.0f);
  EXPECT_NEAR(rate_.Update(2.01f, DT), 0.25f, 1e-3f);  // 1 rad/s × 0.01 / 0.04
}

TEST_F(AngleRateTest, NonFiniteAngleChangesNothing)
{
  rate_.Update(angle_, DT);
  Advance(0.01f, 50);
  const float before = rate_.GetRate();
  EXPECT_FLOAT_EQ(rate_.Update(std::numeric_limits<float>::quiet_NaN(), DT), before);
  EXPECT_FLOAT_EQ(rate_.Update(std::numeric_limits<float>::infinity(), DT), before);
  // 前の角度は覚えたまま: 次の 1 回は、その間の動き（0.01 rad）をそのまま差分にする
  Advance(0.01f, 1);
  EXPECT_NEAR(rate_.GetRate(), 1.0f, 1e-3f);
}

// dt が使えないときは、速さを変えずに角度だけ覚える（次の 1 回が跳ばない）
TEST_F(AngleRateTest, BadDtKeepsRateAndRemembersAngle)
{
  rate_.Update(0.0f, DT);
  EXPECT_FLOAT_EQ(rate_.Update(0.5f, 0.0f), 0.0f);
  EXPECT_FLOAT_EQ(rate_.Update(1.0f, -1.0f), 0.0f);
  EXPECT_FLOAT_EQ(rate_.Update(1.5f, std::numeric_limits<float>::quiet_NaN()), 0.0f);
  EXPECT_NEAR(rate_.Update(1.51f, DT), 0.25f, 1e-3f);
}

}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
