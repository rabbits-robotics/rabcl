#include <gtest/gtest.h>

#include <cmath>

#include "rabcl/controller/body_posture.hpp"

namespace rabcl
{

class BodyPostureTest : public ::testing::Test
{
protected:
  static constexpr float PI = static_cast<float>(M_PI);
  // gamma の寸法（設計書 2026-10-25-gamma-leg-linkage-design.md）。脚は対角（FR −45°, FL +45°, BR −135°, BL +135°）
  static constexpr LegLinkageConfig LINKAGE = {
    0.041f, 1.0471976f, 0.03975f, 0.060f, -0.026f, -0.049f, 0.0f, 0.0175f, 0.0383f, -0.044f,
    1.5707963f};
  static constexpr float DROP_MIN = 0.06906f;  // θ 0.15 rad
  static constexpr float DROP_MAX = 0.11527f;  // θ 1.42 rad
  BodyPosture posture_{BodyPostureConfig{
      LINKAGE, DROP_MIN, DROP_MAX, 0.164f,
      {-PI / 4.0f, PI / 4.0f, -3.0f * PI / 4.0f, 3.0f * PI / 4.0f}}};
  float out_[4] = {};

  // 出力の θ を車輪の下がりに戻して比べる
  float Drop(int i) const
  {
    LegPose p;
    EXPECT_TRUE(posture_.linkage().Forward(out_[i], p));
    return p.wheel_drop;
  }

  void ExpectDrops(float fr, float fl, float br, float bl)
  {
    EXPECT_NEAR(Drop(0), fr, 1e-4f) << "FR";
    EXPECT_NEAR(Drop(1), fl, 1e-4f) << "FL";
    EXPECT_NEAR(Drop(2), br, 1e-4f) << "BR";
    EXPECT_NEAR(Drop(3), bl, 1e-4f) << "BL";
  }
};

TEST_F(BodyPostureTest, HeightMapsToDropLinearly)
{
  posture_.Solve(0.0f, 0.0f, 0.0f, 0.0f, out_);
  for (float v : out_) {
    EXPECT_NEAR(v, 0.15f, 1e-3f);
  }
  posture_.Solve(1.0f, 0.0f, 0.0f, 0.0f, out_);
  for (float v : out_) {
    EXPECT_NEAR(v, 1.42f, 1e-3f);
  }
  posture_.Solve(0.5f, 0.0f, 0.0f, 0.0f, out_);
  ExpectDrops(0.092163f, 0.092163f, 0.092163f, 0.092163f);
}

// 傾きは「一番高くなる脚を車高の位置に置き、他の脚を下げる」（片側下げ）。
// しゃがみとリーンが同時に起きない前提で、可動域の下側を共用する（設計 2026-11-30）。
// 車高 0.75 の下がりは 0.103718。傾き 0.1 rad × 半径 0.164 × sin 45° = 0.011597 の差を
// 両側に付けると左右差は 0.023193 → 下がる側は 0.080524、高い側は 0.103718 のまま
TEST_F(BodyPostureTest, RollPositiveLowersRightSide)
{
  posture_.Solve(0.75f, 0.1f, 0.0f, 0.0f, out_);
  ExpectDrops(0.080524f, 0.103718f, 0.080524f, 0.103718f);
}

TEST_F(BodyPostureTest, RollNegativeLowersLeftSide)
{
  posture_.Solve(0.75f, -0.1f, 0.0f, 0.0f, out_);
  ExpectDrops(0.103718f, 0.080524f, 0.103718f, 0.080524f);
}

TEST_F(BodyPostureTest, PitchPositiveLowersFront)
{
  posture_.Solve(0.75f, 0.0f, 0.1f, 0.0f, out_);
  ExpectDrops(0.080524f, 0.080524f, 0.103718f, 0.103718f);
}

TEST_F(BodyPostureTest, YawOffsetRotatesTiltIntoChassisFrame)
{
  // 首が左 90° を向いているとき、カメラの「前が下がる」は車体の「左が下がる」
  posture_.Solve(0.75f, 0.0f, 0.1f, PI / 2.0f, out_);
  ExpectDrops(0.103718f, 0.080524f, 0.103718f, 0.080524f);
}

TEST_F(BodyPostureTest, YawOffsetPiFlipsSign)
{
  posture_.Solve(0.75f, 0.1f, 0.0f, PI, out_);
  ExpectDrops(0.103718f, 0.080524f, 0.103718f, 0.080524f);
}

TEST_F(BodyPostureTest, LeanAtDefaultHeightClampsLowSideAtDropMin)
{
  // 車高 0.75・ロール 0.15（操作の既定）: 下がる側は 0.068928 で drop_min を 0.13 mm 割るのでクランプ、
  // 高い側は車高の位置から動かない
  posture_.Solve(0.75f, 0.15f, 0.0f, 0.0f, out_);
  ExpectDrops(DROP_MIN, 0.103718f, DROP_MIN, 0.103718f);
}

TEST_F(BodyPostureTest, LeanAtTopHeightDoesNotRaiseAnyLeg)
{
  // 車高 1 でも高い側は drop_max に留まり、下がる側だけ動く（対称式なら上側がクランプされて傾きが半分になる）
  posture_.Solve(1.0f, 0.1f, 0.0f, 0.0f, out_);
  ExpectDrops(DROP_MAX - 0.023193f, DROP_MAX, DROP_MAX - 0.023193f, DROP_MAX);
}

TEST_F(BodyPostureTest, DropRangeOutsideLinkageFallsBackToMechanicalLimits)
{
  // 設定の drop_max がリンクの範囲（0.12086）を超えていても、車高 1 は最低車高にならず θmax 側に寄る
  BodyPosture wide{BodyPostureConfig{
      LINKAGE, 0.03f, 0.13f, 0.164f,
      {-PI / 4.0f, PI / 4.0f, -3.0f * PI / 4.0f, 3.0f * PI / 4.0f}}};
  float out[4] = {};
  wide.Solve(1.0f, 0.0f, 0.0f, 0.0f, out);
  for (float v : out) {
    EXPECT_NEAR(v, 1.5707963f, 1e-3f);
  }
  wide.Solve(0.0f, 0.0f, 0.0f, 0.0f, out);
  for (float v : out) {
    EXPECT_NEAR(v, 0.0f, 1e-3f);
  }
}

TEST_F(BodyPostureTest, SolveClampsEveryLeg)
{
  posture_.Solve(2.0f, 5.0f, -5.0f, 0.3f, out_);
  for (float v : out_) {
    EXPECT_GE(v, 0.15f - 1e-3f);
    EXPECT_LE(v, 1.42f + 1e-3f);
  }
  posture_.Solve(-1.0f, 0.0f, 0.0f, 0.0f, out_);
  for (float v : out_) {
    EXPECT_NEAR(v, 0.15f, 1e-3f);
  }
}

}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
