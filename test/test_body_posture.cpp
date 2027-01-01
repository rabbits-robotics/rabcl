#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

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
    EXPECT_TRUE(posture_.GetLinkage().Forward(out_[i], p));
    return p.wheel_drop;
  }

  void ExpectDrops(float fr, float fl, float br, float bl)
  {
    EXPECT_NEAR(Drop(0), fr, 1e-4f) << "FR";
    EXPECT_NEAR(Drop(1), fl, 1e-4f) << "FL";
    EXPECT_NEAR(Drop(2), br, 1e-4f) << "BR";
    EXPECT_NEAR(Drop(3), bl, 1e-4f) << "BL";
  }

  // å¯¾è§ã®çµã©ããã®ä¸ããã®åã®å·® [m]ã0 ãªã 4 èã 1 ã¤ã®å¹³é¢ã«ä¹ã£ã¦ãã
  float Twist() const
  {
    return (Drop(0) + Drop(3)) - (Drop(1) + Drop(2));
  }

  // 4 èã®ä¸ããããåºããå¾ãã®å¤§ãã [rad]ãå¯¾è§ã® 2 çµã¯ç´äº¤ãã¦ããã®ã§ãå·®ã®äºä¹åã§åºã
  float Tilt() const
  {
    return std::hypot(Drop(0) - Drop(3), Drop(1) - Drop(2)) / (2.0f * 0.164f);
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

TEST_F(BodyPostureTest, LeanAtDefaultHeightIsLimitedToFitRange)
{
  // è»é« 0.75ã»ã­ã¼ã« 0.15ï¼æä½ã®æ¢å®ï¼: ç¸®ããããã®ã¯ 0.034658ãé¦ãæã 45Â° ã§ãåã¾ãå¾ãã¯
  // 0.034658 / (2 Ã 0.164) = 0.105663 radãé¦ãæ­£é¢ãªãå·¦å³å·®ã¯ 0.034658 Ã sin 45Â° = 0.024507 ã§ã
  // ä¸ããå´ã¯ 0.079211ãé«ãå´ã¯è»é«ã®ä½ç½®ããåããªã
  posture_.Solve(0.75f, 0.15f, 0.0f, 0.0f, out_);
  ExpectDrops(0.079211f, 0.103718f, 0.079211f, 0.103718f);
}

TEST_F(BodyPostureTest, TargetsStayPlanarForAnyCombination)
{
  // èãã¨ã«ä¸éã§åãã¨ 4 èã®ç®æ¨ãã­ãããå¯¾è§ã® 2 èã®è·éãæãããã©ã®çµã¿åããã§ãå¹³é¢ã«ä¹ããã¨
  const float heights[] = {0.0f, 0.25f, 0.5f, 0.75f, 1.0f};
  const float tilts[] = {-0.3f, -0.15f, 0.0f, 0.1f, 0.3f};
  for (float height : heights) {
    for (float roll : tilts) {
      for (float pitch : tilts) {
        for (float yaw = -PI; yaw <= PI; yaw += 0.1f) {
          posture_.Solve(height, roll, pitch, yaw, out_);
          ASSERT_NEAR(Twist(), 0.0f, 1e-4f)
            << "height " << height << " roll " << roll << " pitch " << pitch << " yaw " << yaw;
        }
      }
    }
  }
}

TEST_F(BodyPostureTest, LeanTiltDoesNotDependOnYawOffset)
{
  // é¦ãåãã¦ãããªã¼ã³ã®å¾ãã¯å¤ãããªããä¸çªé«ãèã¯è»é«ã®ä½ç½®ãã©ã®èãä¸éãå²ããªã
  for (float yaw = -PI; yaw <= PI; yaw += 0.05f) {
    posture_.Solve(0.75f, 0.15f, 0.0f, yaw, out_);
    EXPECT_NEAR(Tilt(), 0.105663f, 1e-3f) << "yaw " << yaw;
    float highest = Drop(0);
    float lowest = Drop(0);
    for (int i = 1; i < 4; ++i) {
      highest = std::max(highest, Drop(i));
      lowest = std::min(lowest, Drop(i));
    }
    EXPECT_NEAR(highest, 0.103718f, 1e-4f) << "yaw " << yaw;
    EXPECT_GE(lowest, DROP_MIN - 1e-4f) << "yaw " << yaw;
  }
}

TEST_F(BodyPostureTest, TiltLimitGrowsWithHeight)
{
  // è»é« 1 ãªãç¸®ããããã®ã¯ 0.04621 â å¾ãã¯ 0.140884 rad ã¾ã§ãé¦ã®åãã«ãããªã
  for (float yaw = -PI; yaw <= PI; yaw += 0.05f) {
    posture_.Solve(1.0f, 0.15f, 0.0f, yaw, out_);
    EXPECT_NEAR(Tilt(), 0.140884f, 1e-3f) << "yaw " << yaw;
  }
}

TEST_F(BodyPostureTest, TiltLimitKeepsDirection)
{
  // å¾ããåã£ã¦ãåãã¯å¤ãããªã: å¤§ããæä»¤ã¨ãåãåãã®å°ããæä»¤ã§ãå¯¾è§ã®å·®ã®æ¯ãåã
  posture_.Solve(0.75f, 0.3f, 0.4f, 0.2f, out_);
  const float big_a = Drop(0) - Drop(3);
  const float big_b = Drop(1) - Drop(2);
  EXPECT_NEAR(Tilt(), 0.105663f, 1e-3f);
  posture_.Solve(0.75f, 0.03f, 0.04f, 0.2f, out_);
  const float small_a = Drop(0) - Drop(3);
  const float small_b = Drop(1) - Drop(2);
  EXPECT_NEAR(Tilt(), 0.05f, 1e-3f);
  const float ratio = 0.105663f / 0.05f;
  EXPECT_NEAR(big_a, small_a * ratio, 2e-4f);
  EXPECT_NEAR(big_b, small_b * ratio, 2e-4f);
}

TEST_F(BodyPostureTest, CrouchLeavesNoTilt)
{
  // ãããã¿ï¼è»é« 0ï¼ã¯ç¸®ããä½è£ãç¡ãã®ã§ãå¾ããå¥ãã¦ã 4 èã¨ãä¸é
  posture_.Solve(0.0f, 0.15f, 0.1f, 0.6f, out_);
  ExpectDrops(DROP_MIN, DROP_MIN, DROP_MIN, DROP_MIN);
}

TEST_F(BodyPostureTest, NonFiniteTiltIsTreatedAsLevel)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  posture_.Solve(0.75f, nan, 0.0f, 0.0f, out_);
  ExpectDrops(0.103718f, 0.103718f, 0.103718f, 0.103718f);
  posture_.Solve(0.75f, 0.1f, -inf, 0.3f, out_);
  ExpectDrops(0.103718f, 0.103718f, 0.103718f, 0.103718f);
  posture_.Solve(0.75f, inf, nan, 0.0f, out_);
  ExpectDrops(0.103718f, 0.103718f, 0.103718f, 0.103718f);
}

TEST_F(BodyPostureTest, NonPositiveTiltRadiusGivesNoTilt)
{
  BodyPosture flat{BodyPostureConfig{
      LINKAGE, DROP_MIN, DROP_MAX, -0.164f,
      {-PI / 4.0f, PI / 4.0f, -3.0f * PI / 4.0f, 3.0f * PI / 4.0f}}};
  float out[4] = {};
  flat.Solve(0.75f, 0.15f, 0.0f, 0.0f, out);
  for (float v : out) {
    LegPose p;
    ASSERT_TRUE(flat.GetLinkage().Forward(v, p));
    EXPECT_NEAR(p.wheel_drop, 0.103718f, 1e-4f);
  }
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
