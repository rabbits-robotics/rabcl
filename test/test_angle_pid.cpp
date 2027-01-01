#include <gtest/gtest.h>
#include <cmath>
#include "rabcl/controller/angle_pid.hpp"
#include "rabcl/controller/pd_gravity_ff.hpp"

namespace rabcl
{

class AnglePidTest : public ::testing::Test
{
protected:
  // kp 100, ki 200, kd 10, output_max 1000, integral_max 30, integral_zone 0.2, integral_deadband 0.01,
  // integral_vel_max 0.5
  const AnglePidConfig config_{100.0f, 200.0f, 10.0f, 1000.0f, 30.0f, 0.2f, 0.01f, 0.5f};
  AnglePid pid_{config_};
};

// 積分が進まない条件（誤差が zone の外）で、速度の目標が 0 なら、いままでの PD と同じ
TEST_F(AnglePidTest, MatchesPdGravityFfWithoutIntegral)
{
  PdGravityFf pd(100.0f, 10.0f, 0.0f, 1000.0f);
  const float out = pid_.Calc(0.5f, 0.0f, 0.0f, 1.0f, 0.01f);
  EXPECT_FLOAT_EQ(out, pd.CalcAngular(0.5f, 0.0f, 1.0f));
  EXPECT_FLOAT_EQ(out, 40.0f);  // 100 * 0.5 − 10 * 1.0
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), 0.0f);
}

// 動く目標を、同じ速さで追っているときは、D 項が引き戻さない
TEST_F(AnglePidTest, VelocityTargetCancelsDamping)
{
  EXPECT_FLOAT_EQ(pid_.Calc(0.0f, 2.0f, 0.0f, 2.0f, 0.0f), 0.0f);
  EXPECT_FLOAT_EQ(pid_.Calc(0.0f, 0.0f, 0.0f, 2.0f, 0.0f), -20.0f);  // 速度の目標が 0 なら、いままでどおり
}

TEST_F(AnglePidTest, IntegralAccumulates)
{
  // 1 回で ki * err * dt = 200 * 0.1 * 0.01 = 0.2
  EXPECT_NEAR(pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.01f), 10.2f, 1e-4f);
  EXPECT_NEAR(pid_.GetIntegral(), 0.2f, 1e-4f);
  for (int i = 0; i < 9; ++i) {
    pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  EXPECT_NEAR(pid_.GetIntegral(), 2.0f, 1e-4f);
}

TEST_F(AnglePidTest, IntegralClampsAtMax)
{
  float out = 0.0f;
  for (int i = 0; i < 1000; ++i) {
    out = pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), 30.0f);
  EXPECT_NEAR(out, 40.0f, 1e-4f);
  for (int i = 0; i < 1000; ++i) {
    pid_.Calc(-0.1f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), -30.0f);  // 負の側も同じ上限
}

// 視点を大きく振った直後などの大きな誤差では、積もらせない
TEST_F(AnglePidTest, NoIntegrationOutsideZone)
{
  for (int i = 0; i < 10; ++i) {
    pid_.Calc(0.3f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), 0.0f);
  for (int i = 0; i < 10; ++i) {
    pid_.Calc(-0.3f, 0.0f, 0.0f, 0.0f, 0.01f);  // 負の側も（正と交互に呼ぶと、積もっても打ち消し合って見逃す）
  }
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), 0.0f);
}

// 静止摩擦と組み合わさって行ったり来たりしないよう、小さな誤差では積もらせない
TEST_F(AnglePidTest, NoIntegrationInsideDeadband)
{
  for (int i = 0; i < 10; ++i) {
    pid_.Calc(0.005f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), 0.0f);
}

TEST_F(AnglePidTest, NoIntegrationWhileSaturated)
{
  AnglePid pid(AnglePidConfig{100.0f, 200.0f, 10.0f, 5.0f, 30.0f, 0.2f, 0.01f, 0.5f});
  float out = 0.0f;
  for (int i = 0; i < 10; ++i) {
    out = pid.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.01f);  // kp * err = 10 が上限 5 を超えている
  }
  EXPECT_FLOAT_EQ(pid.GetIntegral(), 0.0f);
  EXPECT_FLOAT_EQ(out, 5.0f);
}

// 出力の上限には、積分を足した値で当たる（P 項だけでは届かなくても、積分が押し上げて届いたら止まる）。負の側も同じ
TEST_F(AnglePidTest, IntegrationStopsWhenIntegralReachesOutputLimit)
{
  AnglePid pid(AnglePidConfig{100.0f, 200.0f, 10.0f, 10.5f, 30.0f, 0.2f, 0.01f, 0.5f});
  float out = 0.0f;
  for (int i = 0; i < 10; ++i) {
    out = pid.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.01f);  // kp * err = 10。積分 0.6 で 10.6 になり、上限 10.5 に当たる
  }
  EXPECT_NEAR(pid.GetIntegral(), 0.6f, 1e-4f);
  EXPECT_FLOAT_EQ(out, 10.5f);
  pid.Reset();
  for (int i = 0; i < 10; ++i) {
    out = pid.Calc(-0.1f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  EXPECT_NEAR(pid.GetIntegral(), -0.6f, 1e-4f);
  EXPECT_FLOAT_EQ(out, -10.5f);
}

// 視点を動かしている間と、止めた直後に追いつく間は、D 項の遅れで誤差が出る。それを積もらせると、止まったあとに行き過ぎる
TEST_F(AnglePidTest, NoIntegrationWhileMovingRelativeToTarget)
{
  for (int i = 0; i < 10; ++i) {
    pid_.Calc(0.1f, 0.0f, 0.0f, 1.0f, 0.01f);   // 速度の目標 0 に対して 1.0 rad/s で動いている
    pid_.Calc(0.1f, 0.0f, 0.0f, -1.0f, 0.01f);
  }
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), 0.0f);
}

// 動く目標を同じ速さで追っている間（無限回転中）は、速度の目標との差が小さいので積もる
TEST_F(AnglePidTest, IntegratesWhileTrackingMovingTarget)
{
  pid_.Calc(0.1f, -4.0f, 0.0f, -4.0f, 0.01f);
  EXPECT_NEAR(pid_.GetIntegral(), 0.2f, 1e-4f);
  pid_.Calc(0.1f, -4.0f, 0.0f, -3.6f, 0.01f);  // 差 0.4 rad/s は integral_vel_max 0.5 以下
  EXPECT_NEAR(pid_.GetIntegral(), 0.4f, 1e-4f);
}

// 積もらせない条件のときも、積もった分は消さずに持ち続ける（傾いた首の軸で、重さの偏りを支え続ける）
TEST_F(AnglePidTest, IntegralHoldsWhenNotIntegrating)
{
  for (int i = 0; i < 10; ++i) {
    pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  ASSERT_NEAR(pid_.GetIntegral(), 2.0f, 1e-4f);
  EXPECT_NEAR(pid_.Calc(0.005f, 0.0f, 0.0f, 0.0f, 0.01f), 2.5f, 1e-4f);   // 不感帯の中: 100 * 0.005 + 2.0
  EXPECT_NEAR(pid_.Calc(0.3f, 0.0f, 0.0f, 0.0f, 0.01f), 32.0f, 1e-4f);    // zone の外: 100 * 0.3 + 2.0
  EXPECT_NEAR(pid_.Calc(0.1f, 0.0f, 0.0f, 1.0f, 0.01f), 2.0f, 1e-4f);     // 動いている: 10 − 10 + 2.0
  EXPECT_NEAR(pid_.GetIntegral(), 2.0f, 1e-4f);
}

TEST_F(AnglePidTest, ResetClearsIntegral)
{
  for (int i = 0; i < 10; ++i) {
    pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  ASSERT_GT(pid_.GetIntegral(), 1.0f);
  pid_.Reset();
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), 0.0f);
  EXPECT_FLOAT_EQ(pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.0f), 10.0f);  // 積分の分が残っていない
}

TEST_F(AnglePidTest, IntegralUnwindsWithOppositeError)
{
  for (int i = 0; i < 10; ++i) {
    pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  for (int i = 0; i < 10; ++i) {
    pid_.Calc(-0.1f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  EXPECT_NEAR(pid_.GetIntegral(), 0.0f, 1e-5f);
}

// 誤差が ±π をまたぐときは、近い側へ向かう
TEST_F(AnglePidTest, WrapsAcrossPi)
{
  const float expected = 100.0f * (6.2f - 2.0f * static_cast<float>(M_PI));  // −8.32
  EXPECT_NEAR(pid_.Calc(3.1f, 0.0f, -3.1f, 0.0f, 0.0f), expected, 0.01f);
  EXPECT_NEAR(pid_.Calc(-3.1f, 0.0f, 3.1f, 0.0f, 0.0f), -expected, 0.01f);
}

TEST_F(AnglePidTest, NonPositiveDtDoesNotIntegrate)
{
  EXPECT_FLOAT_EQ(pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.0f), 10.0f);
  EXPECT_FLOAT_EQ(pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, -1.0f), 10.0f);
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), 0.0f);
}

// ゲインを、動かしたまま差し替える
TEST_F(AnglePidTest, SetConfigChangesGains)
{
  AnglePidConfig config = config_;
  config.kp = 200.0f;
  config.kd = 30.0f;
  config.output_max = 50.0f;
  pid_.SetConfig(config);
  EXPECT_FLOAT_EQ(pid_.GetConfig().kp, 200.0f);
  EXPECT_FLOAT_EQ(pid_.Calc(0.2f, 0.0f, 0.0f, 1.0f, 0.0f), 10.0f);  // 200 * 0.2 − 30 * 1.0
  EXPECT_FLOAT_EQ(pid_.Calc(0.5f, 0.0f, 0.0f, 0.0f, 0.0f), 50.0f);  // 新しい上限
}

// ki を差し替えても、積もった積分（出力の単位）はそのまま = 出力が跳ばない
TEST_F(AnglePidTest, SetConfigKeepsIntegral)
{
  for (int i = 0; i < 10; ++i) {
    pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  const float before = pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.0f);
  AnglePidConfig config = config_;
  config.ki = 2000.0f;
  pid_.SetConfig(config);
  EXPECT_NEAR(pid_.GetIntegral(), 2.0f, 1e-4f);
  EXPECT_FLOAT_EQ(pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.0f), before);
}

// 積分の上限を下げたら、積もった分をその場で切る
TEST_F(AnglePidTest, SetConfigClampsIntegralToNewLimit)
{
  for (int i = 0; i < 100; ++i) {
    pid_.Calc(0.1f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  EXPECT_NEAR(pid_.GetIntegral(), 20.0f, 1e-3f);
  AnglePidConfig config = config_;
  config.integral_max = 5.0f;
  pid_.SetConfig(config);
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), 5.0f);
  for (int i = 0; i < 100; ++i) {
    pid_.Calc(-0.1f, 0.0f, 0.0f, 0.0f, 0.01f);
  }
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), -5.0f);
  config.integral_max = 1.0f;
  pid_.SetConfig(config);
  EXPECT_FLOAT_EQ(pid_.GetIntegral(), -1.0f);
}

}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
