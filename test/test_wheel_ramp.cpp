#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rabcl/controller/wheel_ramp.hpp"

namespace rabcl
{

class WheelRampTest : public ::testing::Test
{
protected:
  static constexpr float DT = 0.01f;
  static constexpr float TOL = 1e-4f;
  static constexpr float STEP = 0.4f;  // accel 40 rad/s² × 0.01 s

  // accel 40 rad/s²、4 輪の平均 → 車体の旋回の係数 0.25
  static WheelRampConfig Config() {return WheelRampConfig{40.0f, 0.25f};}

  void Step(float fr, float fl, float br, float bl, int n = 1, float dt = DT)
  {
    const float target[4] = {fr, fl, br, bl};
    for (int i = 0; i < n; ++i) {
      ramp_.Update(target, dt);
    }
  }

  void StepAll(float v, int n = 1) {Step(v, v, v, v, n);}

  void ExpectWheels(float fr, float fl, float br, float bl, float tol = TOL)
  {
    EXPECT_NEAR(ramp_.GetWheel(0), fr, tol);
    EXPECT_NEAR(ramp_.GetWheel(1), fl, tol);
    EXPECT_NEAR(ramp_.GetWheel(2), br, tol);
    EXPECT_NEAR(ramp_.GetWheel(3), bl, tol);
  }

  void SetUp() override {ramp_.SetMode(false, true);}

  WheelRamp ramp_{Config()};
};

// --- 4 輪の指令 ---

TEST_F(WheelRampTest, StartsAtZero)
{
  WheelRamp ramp(Config());
  for (int i = 0; i < 4; ++i) {
    EXPECT_FLOAT_EQ(ramp.GetWheel(i), 0.0f);
  }
  EXPECT_FLOAT_EQ(ramp.GetWz(), 0.0f);
  EXPECT_FALSE(ramp.IsTrackingYaw());
  EXPECT_FLOAT_EQ(ramp.GetYawRateTarget(), 0.0f);
}

TEST_F(WheelRampTest, RisesAtAccelAndStopsAtTarget)
{
  Step(-8.0f, 8.0f, -8.0f, 8.0f);
  ExpectWheels(-STEP, STEP, -STEP, STEP);
  Step(-8.0f, 8.0f, -8.0f, 8.0f, 9);
  ExpectWheels(-4.0f, 4.0f, -4.0f, 4.0f);
  Step(-8.0f, 8.0f, -8.0f, 8.0f, 10);
  ExpectWheels(-8.0f, 8.0f, -8.0f, 8.0f);
  Step(-8.0f, 8.0f, -8.0f, 8.0f, 10);
  EXPECT_FLOAT_EQ(ramp_.GetWheel(0), -8.0f);  // 目標で止まる（通り過ぎない）
  EXPECT_FLOAT_EQ(ramp_.GetWheel(1), 8.0f);
}

TEST_F(WheelRampTest, FallsAtTheSameRate)
{
  Step(-8.0f, 8.0f, -8.0f, 8.0f, 30);
  StepAll(0.0f, 5);
  ExpectWheels(-6.0f, 6.0f, -6.0f, 6.0f);
  StepAll(0.0f, 20);
  for (int i = 0; i < 4; ++i) {
    EXPECT_FLOAT_EQ(ramp_.GetWheel(i), 0.0f);
  }
}

// 変化の大きさが車輪で違っても、同じ割合で寄せる（先に着く車輪が出ない = 途中の向きがずれない）
TEST_F(WheelRampTest, UnequalChangesArriveTogether)
{
  Step(8.0f, 4.0f, -2.0f, 0.0f, 10);
  ExpectWheels(4.0f, 2.0f, -1.0f, 0.0f);
  Step(8.0f, 4.0f, -2.0f, 0.0f, 9);
  ExpectWheels(7.6f, 3.8f, -1.9f, 0.0f);
  Step(8.0f, 4.0f, -2.0f, 0.0f, 1);
  ExpectWheels(8.0f, 4.0f, -2.0f, 0.0f);
}

TEST_F(WheelRampTest, NoWheelChangesFasterThanAccel)
{
  const float targets[][4] = {
    {-11.3f, 11.3f, -11.3f, 11.3f}, {16.0f, 0.0f, 0.0f, -16.0f}, {17.5f, 17.5f, 17.5f, 17.5f},
    {24.0f, 11.0f, 24.0f, 11.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {-3.0f, 7.0f, 1.0f, -20.0f}};
  for (const auto & target : targets) {
    for (int i = 0; i < 23; ++i) {
      float before[4];
      for (int w = 0; w < 4; ++w) {
        before[w] = ramp_.GetWheel(w);
      }
      ramp_.Update(target, DT);
      for (int w = 0; w < 4; ++w) {
        EXPECT_LE(std::fabs(ramp_.GetWheel(w) - before[w]), STEP + 1e-5f);
      }
    }
  }
}

TEST_F(WheelRampTest, LargeDtDoesNotOvershoot)
{
  Step(8.0f, -4.0f, 2.0f, 0.0f, 1, 10.0f);
  EXPECT_FLOAT_EQ(ramp_.GetWheel(0), 8.0f);
  EXPECT_FLOAT_EQ(ramp_.GetWheel(1), -4.0f);
  EXPECT_FLOAT_EQ(ramp_.GetWheel(2), 2.0f);
  EXPECT_FLOAT_EQ(ramp_.GetWheel(3), 0.0f);
}

TEST_F(WheelRampTest, WheelIndexOutOfRangeIsZero)
{
  StepAll(8.0f, 30);
  EXPECT_FLOAT_EQ(ramp_.GetWheel(-1), 0.0f);
  EXPECT_FLOAT_EQ(ramp_.GetWheel(4), 0.0f);
}

// --- 車体の旋回 ---

TEST_F(WheelRampTest, WzIsMeanOfRampedWheelsTimesFactor)
{
  StepAll(16.0f, 20);
  EXPECT_NEAR(ramp_.GetWz(), 2.0f, TOL);  // 途中: 平均 8 rad/s × 0.25
  StepAll(16.0f, 30);
  EXPECT_FLOAT_EQ(ramp_.GetWz(), 4.0f);
  // 並進分（4 輪の和が 0）が乗っても変わらない
  Step(16.0f - 5.0f, 16.0f + 5.0f, 16.0f - 3.0f, 16.0f + 3.0f, 30);
  EXPECT_NEAR(ramp_.GetWz(), 4.0f, TOL);
}

TEST_F(WheelRampTest, NegativeFactorFlipsWz)
{
  WheelRamp ramp(WheelRampConfig{40.0f, -0.25f});
  ramp.SetMode(true, true);
  const float target[4] = {16.0f, 16.0f, 16.0f, 16.0f};
  for (int i = 0; i < 50; ++i) {
    ramp.Update(target, DT);
  }
  EXPECT_FLOAT_EQ(ramp.GetWz(), -4.0f);
  EXPECT_FLOAT_EQ(ramp.GetYawRateTarget(), 4.0f);
}

// --- 胴体の向きの追跡と、首 Yaw の速度の目標 ---

TEST_F(WheelRampTest, ManualTurnDoesNotTrackYaw)
{
  StepAll(4.0f, 30);
  EXPECT_FLOAT_EQ(ramp_.GetWz(), 1.0f);
  EXPECT_FALSE(ramp_.IsTrackingYaw());
  EXPECT_FLOAT_EQ(ramp_.GetYawRateTarget(), 0.0f);
}

TEST_F(WheelRampTest, YawTrackingStartsWithSpinMode)
{
  ramp_.SetMode(true, true);
  EXPECT_TRUE(ramp_.IsTrackingYaw());  // 車輪が回り始める前から
  EXPECT_FLOAT_EQ(ramp_.GetYawRateTarget(), 0.0f);
}

TEST_F(WheelRampTest, YawRateTargetFollowsRampedWzWhileTracking)
{
  ramp_.SetMode(true, true);
  StepAll(16.0f, 20);
  EXPECT_NEAR(ramp_.GetYawRateTarget(), -2.0f, TOL);  // 入りの傾きの途中
  StepAll(16.0f, 30);
  EXPECT_FLOAT_EQ(ramp_.GetYawRateTarget(), -4.0f);
  ramp_.SetMode(false, true);
  StepAll(0.0f, 20);
  EXPECT_NEAR(ramp_.GetYawRateTarget(), -2.0f, TOL);  // 終わりの傾きの途中
}

TEST_F(WheelRampTest, YawTrackingHoldsAfterSpinModeUntilWheelsSettle)
{
  ramp_.SetMode(true, true);
  StepAll(16.0f, 60);
  ramp_.SetMode(false, true);
  EXPECT_TRUE(ramp_.IsTrackingYaw());  // 離した直後は、まだ回っている
  // 16 rad/s から 40 rad/s² で 0.4 s。止まるまで追い続ける
  int held = 0;
  for (int i = 0; i < 100; ++i) {
    StepAll(0.0f);
    if (!ramp_.IsTrackingYaw()) {
      break;
    }
    EXPECT_GT(ramp_.GetWz(), 0.0f);
    ++held;
  }
  EXPECT_NEAR(held, 39, 1);
  EXPECT_NEAR(ramp_.GetWz(), 0.0f, 1e-3f);  // 追跡が切れた回には、旋回が目標に着いている
  EXPECT_FLOAT_EQ(ramp_.GetYawRateTarget(), 0.0f);
}

// 手動の旋回を入れたまま無限回転を切る: 車輪が手動の旋回の分に着いたら、追跡を切る
TEST_F(WheelRampTest, YawTrackingEndsWhenWheelsReachManualTurn)
{
  ramp_.SetMode(true, true);
  StepAll(20.0f, 60);
  ramp_.SetMode(false, true);
  StepAll(4.0f, 39);
  EXPECT_TRUE(ramp_.IsTrackingYaw());
  StepAll(4.0f, 2);
  EXPECT_FALSE(ramp_.IsTrackingYaw());
  EXPECT_FLOAT_EQ(ramp_.GetWz(), 1.0f);
  EXPECT_FLOAT_EQ(ramp_.GetYawRateTarget(), 0.0f);
}

// 並進分が動いていても、旋回の分が着くまでは切らない / 着いたら切る
TEST_F(WheelRampTest, YawTrackingEndIgnoresTranslation)
{
  ramp_.SetMode(true, true);
  Step(16.0f - 6.0f, 16.0f + 6.0f, 16.0f - 6.0f, 16.0f + 6.0f, 80);
  ramp_.SetMode(false, true);
  // 並進分の向きを毎回入れ替える（首の向きが変わって、配分が動き続ける場合）
  bool tracking = true;
  int held = 0;
  for (int i = 0; i < 200 && tracking; ++i) {
    const float t = (i % 2 == 0) ? 6.0f : 5.8f;
    Step(-t, t, -t, t);
    tracking = ramp_.IsTrackingYaw();
    if (tracking) {
      EXPECT_GT(std::fabs(ramp_.GetWz()), 2.5e-4f);
      ++held;
    }
  }
  EXPECT_FALSE(tracking);
  EXPECT_GE(held, 39);
  EXPECT_NEAR(ramp_.GetWz(), 0.0f, 1e-3f);
}

TEST_F(WheelRampTest, SpinModeTappedBeforeWheelsMoveEndsTracking)
{
  ramp_.SetMode(true, true);
  ramp_.SetMode(false, true);
  EXPECT_TRUE(ramp_.IsTrackingYaw());
  StepAll(0.0f);
  EXPECT_FALSE(ramp_.IsTrackingYaw());
}

// --- 電源断、異常な入力 ---

TEST_F(WheelRampTest, UnpoweredResetsWheelsAtOnce)
{
  ramp_.SetMode(true, true);
  Step(16.0f - 6.0f, 16.0f + 6.0f, 16.0f - 6.0f, 16.0f + 6.0f, 80);
  ramp_.SetMode(true, false);
  for (int i = 0; i < 4; ++i) {
    EXPECT_FLOAT_EQ(ramp_.GetWheel(i), 0.0f);
  }
  EXPECT_FLOAT_EQ(ramp_.GetWz(), 0.0f);
  EXPECT_FLOAT_EQ(ramp_.GetYawRateTarget(), 0.0f);
  EXPECT_TRUE(ramp_.IsTrackingYaw());  // モードが入っている間は追う（車輪の電源に依らない）
  // 電源が無い間に Update が呼ばれても動かない
  StepAll(16.0f, 5);
  EXPECT_FLOAT_EQ(ramp_.GetWheel(0), 0.0f);
  // 復電: 0 から上がる
  ramp_.SetMode(true, true);
  StepAll(16.0f);
  ExpectWheels(STEP, STEP, STEP, STEP);
}

TEST_F(WheelRampTest, UnpoweredWithoutSpinModeEndsTracking)
{
  ramp_.SetMode(true, true);
  StepAll(16.0f, 60);
  ramp_.SetMode(false, false);
  EXPECT_FALSE(ramp_.IsTrackingYaw());
  ramp_.SetMode(false, true);
  EXPECT_FALSE(ramp_.IsTrackingYaw());
}

TEST_F(WheelRampTest, NonFiniteTargetIsTreatedAsZero)
{
  const float nan = std::nanf("");
  const float inf = std::numeric_limits<float>::infinity();
  StepAll(8.0f, 30);
  Step(nan, 8.0f, -inf, 8.0f, 5);
  ExpectWheels(6.0f, 8.0f, 6.0f, 8.0f);
  Step(nan, 8.0f, -inf, 8.0f, 30);
  ExpectWheels(0.0f, 8.0f, 0.0f, 8.0f);
}

TEST_F(WheelRampTest, NonPositiveOrNonFiniteDtKeepsValues)
{
  StepAll(8.0f, 10);
  const float dts[] = {0.0f, -0.01f, std::nanf(""), std::numeric_limits<float>::infinity()};
  for (float dt : dts) {
    Step(0.0f, 16.0f, -3.0f, 8.0f, 1, dt);
    ExpectWheels(4.0f, 4.0f, 4.0f, 4.0f);
  }
}

// --- なだらかにしない設定（いまの動きに戻せること） ---

TEST_F(WheelRampTest, ZeroAccelJumpsToTarget)
{
  for (float accel : {0.0f, -1.0f}) {
    WheelRamp ramp(WheelRampConfig{accel, 0.25f});
    ramp.SetMode(true, true);
    const float spin[4] = {16.0f - 6.0f, 16.0f + 6.0f, 16.0f - 6.0f, 16.0f + 6.0f};
    ramp.Update(spin, 0.0f);  // 最初の呼び出しは dt = 0
    EXPECT_FLOAT_EQ(ramp.GetWheel(0), 10.0f);
    EXPECT_FLOAT_EQ(ramp.GetWheel(1), 22.0f);
    EXPECT_FLOAT_EQ(ramp.GetWz(), 4.0f);
    EXPECT_FLOAT_EQ(ramp.GetYawRateTarget(), -4.0f);
    // モードを切った時点で、追跡も速度の目標も切れる（車輪の指令の更新を待たない）
    ramp.SetMode(false, true);
    EXPECT_FALSE(ramp.IsTrackingYaw());
    EXPECT_FLOAT_EQ(ramp.GetYawRateTarget(), 0.0f);
    const float stop[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    ramp.Update(stop, DT);
    EXPECT_FLOAT_EQ(ramp.GetWheel(1), 0.0f);
  }
}

TEST_F(WheelRampTest, ResetClearsEverything)
{
  ramp_.SetMode(true, true);
  StepAll(16.0f, 60);
  ramp_.Reset();
  for (int i = 0; i < 4; ++i) {
    EXPECT_FLOAT_EQ(ramp_.GetWheel(i), 0.0f);
  }
  EXPECT_FALSE(ramp_.IsTrackingYaw());
  EXPECT_FLOAT_EQ(ramp_.GetYawRateTarget(), 0.0f);
}

}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
