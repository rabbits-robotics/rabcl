#include <gtest/gtest.h>
#include <cmath>
#include "rabcl/controller/omni_drive.hpp"

namespace rabcl
{

class OmniDriveTest : public ::testing::Test
{
protected:
  static constexpr double kWheelD = 0.06;
  static constexpr double kBodyD = 0.28;
  OmniDrive omni_{kWheelD, kBodyD};
};

TEST_F(OmniDriveTest, ZeroInput)
{
  double fr, fl, br, bl;
  omni_.CalcVel(0.0, 0.0, 0.0, fr, fl, br, bl);
  EXPECT_DOUBLE_EQ(fr, 0.0);
  EXPECT_DOUBLE_EQ(fl, 0.0);
  EXPECT_DOUBLE_EQ(br, 0.0);
  EXPECT_DOUBLE_EQ(bl, 0.0);
}

TEST_F(OmniDriveTest, PureRotation)
{
  double fr, fl, br, bl;
  double vz = 1.0;
  omni_.CalcVel(0.0, 0.0, vz, fr, fl, br, bl);
  double expected = vz * kBodyD / kWheelD;
  EXPECT_DOUBLE_EQ(fr, expected);
  EXPECT_DOUBLE_EQ(fl, expected);
  EXPECT_DOUBLE_EQ(br, expected);
  EXPECT_DOUBLE_EQ(bl, expected);
}

TEST_F(OmniDriveTest, PureTranslationX)
{
  double fr, fl, br, bl;
  omni_.CalcVel(1.0, 0.0, 0.0, fr, fl, br, bl);
  // 対称性チェック
  EXPECT_NEAR(fr, -fl, 1e-9);
  EXPECT_NEAR(br, -bl, 1e-9);
}

TEST_F(OmniDriveTest, WithOffsetRotation)
{
  double fr1, fl1, br1, bl1;
  double fr2, fl2, br2, bl2;
  omni_.CalcVel(1.0, 0.0, 0.0, fr1, fl1, br1, bl1, 0.0);
  omni_.CalcVel(1.0, 0.0, 0.0, fr2, fl2, br2, bl2, M_PI / 2.0);
  // オフセットがあると結果が変わる
  EXPECT_FALSE(std::abs(fr1 - fr2) < 1e-9 &&
        std::abs(fl1 - fl2) < 1e-9 &&
        std::abs(br1 - br2) < 1e-9 &&
        std::abs(bl1 - bl2) < 1e-9);
}

// ---- CalcBodyVel: CalcVel（offset_rot = 0）の逆 ----

// (vx, vy, wz) を CalcVel に通した 4 輪を CalcBodyVel に入れると、元に戻る
void ExpectRoundTrip(OmniDrive & omni, double vx, double vy, double wz)
{
  double fr, fl, br, bl;
  omni.CalcVel(vx, vy, wz, fr, fl, br, bl);
  double out_x = 99.0;
  double out_y = 99.0;
  double out_z = 99.0;
  omni.CalcBodyVel(fr, fl, br, bl, out_x, out_y, out_z);
  EXPECT_NEAR(out_x, vx, 1e-9);
  EXPECT_NEAR(out_y, vy, 1e-9);
  EXPECT_NEAR(out_z, wz, 1e-9);
}

TEST_F(OmniDriveTest, CalcBodyVelInvertsForward)
{
  ExpectRoundTrip(omni_, 0.5, 0.0, 0.0);
}

TEST_F(OmniDriveTest, CalcBodyVelInvertsSideways)
{
  ExpectRoundTrip(omni_, 0.0, -0.3, 0.0);
}

TEST_F(OmniDriveTest, CalcBodyVelInvertsRotation)
{
  ExpectRoundTrip(omni_, 0.0, 0.0, 2.0);
}

TEST_F(OmniDriveTest, CalcBodyVelInvertsCombined)
{
  ExpectRoundTrip(omni_, 0.4, -0.2, 1.5);
}

TEST_F(OmniDriveTest, CalcBodyVelIsFiniteForInconsistentWheels)
{
  // 1 輪だけ回っている（4 輪が矛盾する）。最小二乗の答えが有限で返る
  double vx, vy, vz;
  omni_.CalcBodyVel(10.0, 0.0, 0.0, 0.0, vx, vy, vz);
  EXPECT_TRUE(std::isfinite(vx));
  EXPECT_TRUE(std::isfinite(vy));
  EXPECT_NEAR(vz, 2.5 * kWheelD / kBodyD, 1e-12);  // 4 輪の平均が旋回分
}

TEST_F(OmniDriveTest, CalcBodyVelOfZeroIsZero)
{
  double vx = 99.0;
  double vy = 99.0;
  double vz = 99.0;
  omni_.CalcBodyVel(0.0, 0.0, 0.0, 0.0, vx, vy, vz);
  EXPECT_DOUBLE_EQ(vx, 0.0);
  EXPECT_DOUBLE_EQ(vy, 0.0);
  EXPECT_DOUBLE_EQ(vz, 0.0);
}

}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
