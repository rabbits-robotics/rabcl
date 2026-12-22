#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "rabcl/controller/body_attitude.hpp"

namespace rabcl
{

TEST(BodyAttitude, ImuMinusJointGivesBody)
{
  BodyAttitude body;
  body.UpdateFromImu({1.0f, 0.2f, -0.1f}, {0.3f, 0.05f, 0.02f});
  const Attitude a = body.Get();
  EXPECT_FLOAT_EQ(a.yaw, 0.7f);
  EXPECT_FLOAT_EQ(a.pitch, 0.15f);
  EXPECT_NEAR(a.roll, -0.12f, 1e-6f);
}

TEST(BodyAttitude, ChassisRateIntegratesYawOnly)
{
  BodyAttitude body;
  body.UpdateFromImu({0.0f, 0.2f, 0.1f}, {0.0f, 0.0f, 0.0f});
  body.UpdateFromChassisRate(2.0f, 0.5f);
  const Attitude a = body.Get();
  EXPECT_FLOAT_EQ(a.yaw, 1.0f);
  EXPECT_FLOAT_EQ(a.pitch, 0.2f);
  EXPECT_FLOAT_EQ(a.roll, 0.1f);
}

TEST(BodyAttitude, YawWrapsWhenIntegrating)
{
  BodyAttitude body;
  body.UpdateFromChassisRate(1.0f, 4.0f);  // 4 rad → 4 − 2π
  EXPECT_NEAR(body.Get().yaw, 4.0f - 2.0f * static_cast<float>(M_PI), 1e-5f);
}

TEST(BodyAttitude, AnchorImuKeepsYawContinuous)
{
  // 積分で yaw 1.0 まで来たところで IMU が使えるようになった: IMU の基準（モード投入時 = 0）は
  // 胴体の基準と違うので、今の推定に合わせて繋ぎ、以後は IMU の変化分だけ追う
  BodyAttitude body;
  body.UpdateFromChassisRate(2.0f, 0.5f);  // yaw 1.0
  body.AnchorImu({0.3f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f});  // IMU − 関節角 = −0.2 を 1.0 に合わせる
  EXPECT_NEAR(body.Get().yaw, 1.0f, 1e-6f);
  body.UpdateFromImu({0.4f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f});  // IMU が 0.1 進んだ
  EXPECT_NEAR(body.Get().yaw, 1.1f, 1e-6f);
  body.UpdateFromImu({0.4f, 0.2f, -0.1f}, {0.5f, 0.0f, 0.0f});  // pitch / roll はそのまま
  EXPECT_FLOAT_EQ(body.Get().pitch, 0.2f);
  EXPECT_FLOAT_EQ(body.Get().roll, -0.1f);
}

TEST(BodyAttitude, YawHeldWhileTrackingDisabled)
{
  rabcl::BodyAttitude att;
  att.UpdateFromChassisRate(1.0f, 0.5f);  // yaw 0.5
  att.SetYawTracking(false);
  att.UpdateFromChassisRate(1.0f, 1.0f);  // 無視
  att.UpdateFromImu({2.0f, 0.1f, -0.2f}, {0.0f, 0.0f, 0.0f});  // yaw は無視、pitch / roll は追う
  const rabcl::Attitude body = att.Get();
  EXPECT_NEAR(body.yaw, 0.5f, 1e-6f);
  EXPECT_NEAR(body.pitch, 0.1f, 1e-6f);
  EXPECT_NEAR(body.roll, -0.2f, 1e-6f);
}

TEST(BodyAttitude, YawTrackingResumesFromImuWithoutJump)
{
  rabcl::BodyAttitude att;
  att.UpdateFromChassisRate(1.0f, 0.5f);  // yaw 0.5
  att.SetYawTracking(false);
  att.UpdateFromImu({2.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
  att.SetYawTracking(true);
  att.UpdateFromImu({2.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});  // 再開の最初の IMU で繋ぐ → 0.5 のまま
  EXPECT_NEAR(att.Get().yaw, 0.5f, 1e-6f);
  att.UpdateFromImu({2.3f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});  // 以後は IMU の変化分
  EXPECT_NEAR(att.Get().yaw, 0.8f, 1e-6f);
}

TEST(BodyAttitude, YawTrackingResumesFromChassisRate)
{
  rabcl::BodyAttitude att;
  att.SetYawTracking(false);
  att.UpdateFromChassisRate(1.0f, 1.0f);
  att.SetYawTracking(true);
  att.UpdateFromChassisRate(1.0f, 0.25f);
  EXPECT_NEAR(att.Get().yaw, 0.25f, 1e-6f);
}

TEST(BodyAttitude, ResetZeroes)
{
  BodyAttitude body;
  body.UpdateFromImu({1.0f, 1.0f, 1.0f}, {0.0f, 0.0f, 0.0f});
  body.Reset();
  EXPECT_FLOAT_EQ(body.Get().yaw, 0.0f);
  EXPECT_FLOAT_EQ(body.Get().pitch, 0.0f);
  EXPECT_FLOAT_EQ(body.Get().roll, 0.0f);
}

// 水平のときは、z の角速度が yaw、y の角速度が pitch をそのまま進める。roll は進めない
TEST(BodyAttitude, LeadAdvancesYawAndPitchByGyro)
{
  const float gyro[3] = {5.0f, 0.5f, 2.0f};
  const Attitude a = BodyAttitude::Lead({1.0f, 0.0f, 0.0f}, gyro, 0.04f);
  EXPECT_NEAR(a.yaw, 1.08f, 1e-5f);
  EXPECT_NEAR(a.pitch, 0.02f, 1e-5f);
  EXPECT_FLOAT_EQ(a.roll, 0.0f);
}

TEST(BodyAttitude, LeadZeroChangesNothing)
{
  const float gyro[3] = {1.0f, 2.0f, 3.0f};
  for (float lead : {0.0f, -0.01f, std::numeric_limits<float>::quiet_NaN()}) {
    const Attitude a = BodyAttitude::Lead({1.0f, 0.2f, -0.1f}, gyro, lead);
    EXPECT_FLOAT_EQ(a.yaw, 1.0f);
    EXPECT_FLOAT_EQ(a.pitch, 0.2f);
    EXPECT_FLOAT_EQ(a.roll, -0.1f);
  }
}

// 前が下がっている（pitch 0.5）と、z の角速度のうち yaw に効く分は 1 / cos(pitch) 倍
TEST(BodyAttitude, LeadConvertsBodyRatesToEulerRates)
{
  const float yaw_only[3] = {0.0f, 0.0f, 1.0f};
  const Attitude a = BodyAttitude::Lead({0.0f, 0.5f, 0.0f}, yaw_only, 0.1f);
  EXPECT_NEAR(a.yaw, 0.1f / std::cos(0.5f), 1e-5f);
  EXPECT_NEAR(a.pitch, 0.5f, 1e-6f);
  // 右へ 90° 倒れていると、センサの y は上、z は右を向く（y の回転が yaw、z の回転が pitch の負）
  const float y_only[3] = {0.0f, 1.0f, 0.0f};
  const float half_pi = static_cast<float>(M_PI) / 2.0f;
  const Attitude b = BodyAttitude::Lead({0.0f, 0.0f, half_pi}, y_only, 0.1f);
  EXPECT_NEAR(b.yaw, 0.1f, 1e-5f);
  EXPECT_NEAR(b.pitch, 0.0f, 1e-5f);
  const Attitude c = BodyAttitude::Lead({0.0f, 0.0f, half_pi}, yaw_only, 0.1f);
  EXPECT_NEAR(c.yaw, 0.0f, 1e-5f);
  EXPECT_NEAR(c.pitch, -0.1f, 1e-5f);
}

TEST(BodyAttitude, LeadWrapsYaw)
{
  const float gyro[3] = {0.0f, 0.0f, 2.0f};
  const Attitude a = BodyAttitude::Lead({3.1f, 0.0f, 0.0f}, gyro, 0.05f);
  EXPECT_NEAR(a.yaw, 3.2f - 2.0f * static_cast<float>(M_PI), 1e-5f);
}

// 角速度が有限でない、真上 / 真下を向いている（yaw が決まらない）ときは、進めない
TEST(BodyAttitude, LeadIgnoresUnusableInput)
{
  const float nan_gyro[3] = {0.0f, std::numeric_limits<float>::quiet_NaN(), 1.0f};
  const Attitude a = BodyAttitude::Lead({1.0f, 0.2f, -0.1f}, nan_gyro, 0.04f);
  EXPECT_FLOAT_EQ(a.yaw, 1.0f);
  EXPECT_FLOAT_EQ(a.pitch, 0.2f);
  const float gyro[3] = {0.0f, 1.0f, 1.0f};
  const float half_pi = static_cast<float>(M_PI) / 2.0f;
  const Attitude b = BodyAttitude::Lead({1.0f, half_pi, 0.0f}, gyro, 0.04f);
  EXPECT_FLOAT_EQ(b.yaw, 1.0f);
  EXPECT_FLOAT_EQ(b.pitch, half_pi);
}

}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
