#include <gtest/gtest.h>
#include "rabcl/controller/leg_damper.hpp"

namespace rabcl
{

class LegDamperTest : public ::testing::Test
{
protected:
  // kp 1, kd 0.1, friction_ff 0.25, friction_dead 0.05, friction_full 0.25, velocity_tau 0（ならし無し）, ramp_rate 0.5。
  // 荷重分は Update の引数（テストでは 0.5）
  LegDamper damper_{LegDamperConfig{1.0f, 0.1f, 0.25f, 0.05f, 0.25f, 0.0f, 0.5f}};
};

TEST_F(LegDamperTest, ResetSetsRampedTarget)
{
  damper_.Reset(0.7f);
  EXPECT_FLOAT_EQ(damper_.GetRampedTarget(), 0.7f);
  const MitCommand cmd = damper_.Update(0.7f, 0.7f, 0.0f, 0.01f, 0.5f);
  EXPECT_FLOAT_EQ(cmd.pos, 0.7f);
}

TEST_F(LegDamperTest, RampLimitsTargetSpeed)
{
  damper_.Reset(0.0f);
  MitCommand cmd = damper_.Update(1.0f, 0.0f, 0.0f, 0.1f, 0.5f);
  EXPECT_FLOAT_EQ(cmd.pos, 0.05f);  // 0.5 rad/s * 0.1 s
  for (int i = 0; i < 30; ++i) {
    cmd = damper_.Update(1.0f, 0.0f, 0.0f, 0.1f, 0.5f);
  }
  EXPECT_FLOAT_EQ(cmd.pos, 1.0f);  // 目標で止まる
  cmd = damper_.Update(0.9f, 0.0f, 0.0f, 0.1f, 0.5f);
  EXPECT_FLOAT_EQ(cmd.pos, 0.95f);  // 下る方向も同じ速さ
}

// 摩擦は動きに逆らうので、打ち消す分は動いている向きに足す
TEST_F(LegDamperTest, FrictionFfFollowsVelocityDirection)
{
  damper_.Reset(0.5f);
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, 1.0f, 0.01f, 0.5f).tff, 0.75f);   // 速度が正 → +0.25
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, -1.0f, 0.01f, 0.5f).tff, 0.25f);  // 速度が負 → −0.25
}

TEST_F(LegDamperTest, FrictionFfIsZeroInsideDeadband)
{
  damper_.Reset(0.5f);
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, 0.0f, 0.01f, 0.5f).tff, 0.5f);
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, -0.007f, 0.01f, 0.5f).tff, 0.5f);  // 止まっているときの読み
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, 0.05f, 0.01f, 0.5f).tff, 0.5f);    // 不感帯の縁
}

// 不感帯の縁から friction_full まで、0 から最大へ直線でつながる（境界で出力が跳ばない）
TEST_F(LegDamperTest, FrictionFfIsLinearBetweenDeadAndFull)
{
  damper_.Reset(0.5f);
  EXPECT_NEAR(damper_.Update(0.5f, 0.5f, 0.15f, 0.01f, 0.5f).tff, 0.625f, 1e-6f);   // 中間 → +0.125
  EXPECT_NEAR(damper_.Update(0.5f, 0.5f, -0.15f, 0.01f, 0.5f).tff, 0.375f, 1e-6f);
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, 0.25f, 0.01f, 0.5f).tff, 0.75f);       // friction_full の縁
}

// 目標との差では足さない（差に効くのは、モータの中のバネ kp だけ）
TEST_F(LegDamperTest, FrictionFfIgnoresPositionError)
{
  damper_.Reset(0.5f);
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.4f, 0.0f, 0.01f, 0.5f).tff, 0.5f);  // 差があっても、止まっていれば 0
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.6f, 0.0f, 0.01f, 0.5f).tff, 0.5f);
}

TEST_F(LegDamperTest, VelocityIsSmoothed)
{
  // 時定数 0.02 s、周期 0.004 s → 1 回で 1 / 6 ずつ追いつく
  LegDamper d{LegDamperConfig{1.0f, 0.1f, 0.25f, 0.05f, 0.25f, 0.02f, 0.5f}};
  d.Reset(0.5f);
  // 1 回目: 0 + (1 − 0) / 6 = 0.1667 → (0.1667 − 0.05) / 0.2 = 0.5833
  EXPECT_NEAR(d.Update(0.5f, 0.5f, 1.0f, 0.004f, 0.0f).tff, 0.25f * 0.58333f, 1e-4f);
  for (int i = 0; i < 100; ++i) {
    d.Update(0.5f, 0.5f, 1.0f, 0.004f, 0.0f);
  }
  EXPECT_NEAR(d.Update(0.5f, 0.5f, 1.0f, 0.004f, 0.0f).tff, 0.25f, 1e-4f);  // 追いつく
}

TEST_F(LegDamperTest, ResetClearsSmoothedVelocity)
{
  LegDamper d{LegDamperConfig{1.0f, 0.1f, 0.25f, 0.05f, 0.25f, 0.02f, 0.5f}};
  d.Reset(0.5f);
  for (int i = 0; i < 100; ++i) {
    d.Update(0.5f, 0.5f, 1.0f, 0.004f, 0.0f);
  }
  d.Reset(0.5f);
  EXPECT_FLOAT_EQ(d.Update(0.5f, 0.5f, 0.0f, 0.004f, 0.0f).tff, 0.0f);
}

// friction_full が friction_dead 以下なら、不感帯を超えた所で符号だけ（0 で割らない）
TEST_F(LegDamperTest, FullNotAboveDeadGivesStepWithoutNan)
{
  LegDamper d{LegDamperConfig{1.0f, 0.1f, 0.25f, 0.05f, 0.05f, 0.0f, 0.5f}};
  d.Reset(0.5f);
  EXPECT_FLOAT_EQ(d.Update(0.5f, 0.5f, 0.05f, 0.01f, 0.0f).tff, 0.0f);
  EXPECT_FLOAT_EQ(d.Update(0.5f, 0.5f, 0.06f, 0.01f, 0.0f).tff, 0.25f);
  EXPECT_FLOAT_EQ(d.Update(0.5f, 0.5f, -0.06f, 0.01f, 0.0f).tff, -0.25f);
}

// dt が 0 の呼び出し（最初の 1 回）でも、ならしで 0 割りにならない
TEST_F(LegDamperTest, SmoothingWithZeroDtGivesNoNan)
{
  LegDamper d{LegDamperConfig{1.0f, 0.1f, 0.25f, 0.05f, 0.25f, 0.02f, 0.5f}};
  d.Reset(0.5f);
  EXPECT_FLOAT_EQ(d.Update(0.5f, 0.5f, 1.0f, 0.0f, 0.0f).tff, 0.25f);  // ならさずに、その速度を使う
}

TEST_F(LegDamperTest, ZeroFrictionFfGivesNoNan)
{
  LegDamper d{LegDamperConfig{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f}};  // 偽ファームの設定（ランプだけ使う）
  d.Reset(0.5f);
  EXPECT_FLOAT_EQ(d.Update(0.5f, 0.4f, 1.0f, 0.01f, 0.0f).tff, 0.0f);
}

TEST_F(LegDamperTest, GainsPassThrough)
{
  damper_.Reset(0.3f);
  const MitCommand cmd = damper_.Update(0.3f, 0.3f, 0.0f, 0.01f, 0.5f);
  EXPECT_FLOAT_EQ(cmd.kp, 1.0f);
  EXPECT_FLOAT_EQ(cmd.kd, 0.1f);
  EXPECT_FLOAT_EQ(cmd.vel, 0.0f);
}

TEST_F(LegDamperTest, LoadTorqueAddsToTff)
{
  damper_.Reset(0.5f);
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, 0.0f, 0.01f, 1.25f).tff, 1.25f);  // 止まっている: 荷重分だけ
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, 1.0f, 0.01f, 1.25f).tff, 1.5f);   // + 摩擦分
}

TEST_F(LegDamperTest, UpdateWithZeroDtHoldsTarget)
{
  damper_.Reset(0.2f);
  EXPECT_FLOAT_EQ(damper_.Update(1.0f, 0.2f, 0.0f, 0.0f, 0.5f).pos, 0.2f);
  EXPECT_FLOAT_EQ(damper_.Update(1.0f, 0.2f, 0.0f, -1.0f, 0.5f).pos, 0.2f);
}

}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
