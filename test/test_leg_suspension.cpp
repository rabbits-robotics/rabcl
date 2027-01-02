#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "rabcl/controller/body_posture.hpp"
#include "rabcl/controller/leg_linkage.hpp"
#include "rabcl/controller/leg_suspension.hpp"
#include "rabcl/utils/joint.hpp"

namespace rabcl
{
namespace
{
constexpr int64_t START_US = 1000000;
constexpr int64_t ROUND_US = 4000;  // 1 本の脚に回ってくる間隔
constexpr float PI = static_cast<float>(M_PI);
constexpr float QUARTER_PI = PI / 4.0f;

// 4 節リンクの寸法の例
const LegLinkageConfig LINKAGE = {
  0.041f, PI / 3.0f, 0.03975f, 0.060f, -0.026f, -0.049f, 0.0f, 0.0175f, 0.0383f, -0.044f,
  PI / 2.0f};

LegSuspensionConfig Config()
{
  LegSuspensionConfig config = {};
  config.posture = {
    LINKAGE, 0.06906f, 0.11527f, 0.164f,
    {-QUARTER_PI, QUARTER_PI, -3.0f * QUARTER_PI, 3.0f * QUARTER_PI}};
  config.damper = {3.0f, 0.15f, 0.08f, 0.05f, 0.25f, 0.0f, 4.0f};
  config.load_force = 17.0f;
  config.dt_max_s = 0.05f;
  return config;
}

PoseCommand Pose(float height, float roll = 0.0f, float pitch = 0.0f)
{
  PoseCommand pose;
  pose.present = true;
  pose.height = height;
  pose.roll = roll;
  pose.pitch = pitch;
  return pose;
}

JointStatus Running(float position, bool enable_edge = false)
{
  JointStatus status;
  status.state.position = position;
  status.state.enabled = true;
  status.rx_count = 10;
  status.fresh_count = 10;
  status.enable_edge = enable_edge;
  return status;
}
}  // namespace

TEST(LegSuspension, TrippedAlwaysDisables)
{
  LegSuspension legs(Config());
  JointStatus status = Running(0.7f, true);
  status.tripped = true;
  JointOutput output = legs.Update(0, Pose(1.0f), 0.0f, status, START_US);
  EXPECT_EQ(output.action, JointAction::DISABLE);
  EXPECT_FALSE(output.used_enable_edge);
  status.stale = true;
  status.state.enabled = false;
  output = legs.Update(0, Pose(1.0f), 0.0f, status, START_US + ROUND_US);
  EXPECT_EQ(output.action, JointAction::DISABLE);
}

TEST(LegSuspension, SkipsUntilEnabled)
{
  LegSuspension legs(Config());
  JointStatus disabled = Running(0.7f);
  disabled.state.enabled = false;
  EXPECT_EQ(legs.Update(0, Pose(1.0f), 0.0f, disabled, START_US).action, JointAction::SKIP);
  JointStatus stale = Running(0.7f, true);
  stale.stale = true;
  const JointOutput output = legs.Update(0, Pose(1.0f), 0.0f, stale, START_US);
  EXPECT_EQ(output.action, JointAction::SKIP);
  EXPECT_FALSE(output.used_enable_edge);  // 送っていないので、合図は残す
  JointStatus never = Running(0.7f);
  never.rx_count = 0;
  EXPECT_EQ(legs.Update(0, Pose(1.0f), 0.0f, never, START_US).action, JointAction::SKIP);
}

TEST(LegSuspension, SkipsUnknownLeg)
{
  LegSuspension legs(Config());
  EXPECT_EQ(legs.Update(-1, Pose(1.0f), 0.0f, Running(0.7f), START_US).action, JointAction::SKIP);
  EXPECT_EQ(legs.Update(4, Pose(1.0f), 0.0f, Running(0.7f), START_US).action, JointAction::SKIP);
}

TEST(LegSuspension, StartsFromCurrentAngle)
{
  LegSuspension legs(Config());
  JointOutput output = legs.Update(0, Pose(1.0f), 0.0f, Running(0.7f, true), START_US);
  EXPECT_EQ(output.action, JointAction::COMMAND);
  EXPECT_EQ(output.target, 0.7f);
  EXPECT_EQ(output.command.position, 0.7f);
  EXPECT_TRUE(output.used_enable_edge);
  output = legs.Update(0, Pose(1.0f), 0.0f, Running(0.7f), START_US + ROUND_US);
  EXPECT_FALSE(output.used_enable_edge);

  // 動いている途中で電源が落ち、脚が動いてから戻った
  output = legs.Update(0, Pose(1.0f), 0.0f, Running(0.2f, true), START_US + 500000);
  EXPECT_EQ(output.target, 0.2f);
  EXPECT_TRUE(output.used_enable_edge);
}

// 合図が先に消えていても、最初の指示は 0 rad からではなく、今の角度から
TEST(LegSuspension, StartsFromCurrentAngleWithoutEdge)
{
  LegSuspension legs(Config());
  const JointOutput output = legs.Update(0, Pose(1.0f), 0.0f, Running(0.7f), START_US);
  EXPECT_EQ(output.target, 0.7f);
  EXPECT_FALSE(output.used_enable_edge);
}

TEST(LegSuspension, HoldsWithoutPose)
{
  LegSuspension legs(Config());
  legs.Update(0, PoseCommand(), 0.0f, Running(0.7f, true), START_US);
  // 外から押されて角度が変わっても、目標は動かない
  for (int i = 1; i <= 100; ++i) {
    const JointOutput output =
      legs.Update(0, PoseCommand(), 0.0f, Running(0.5f), START_US + i * ROUND_US);
    EXPECT_EQ(output.action, JointAction::COMMAND);
    EXPECT_EQ(output.target, 0.7f);
  }
}

TEST(LegSuspension, RampsPerLeg)
{
  LegSuspension legs(Config());
  const PoseCommand pose = Pose(1.0f);
  legs.Update(0, pose, 0.0f, Running(0.7f, true), START_US);
  legs.Update(1, pose, 0.0f, Running(0.3f, true), START_US + 1000);
  for (int i = 1; i <= 10; ++i) {
    const int64_t now_us = START_US + i * ROUND_US;
    const float moved = 0.016f * static_cast<float>(i);
    EXPECT_NEAR(legs.Update(0, pose, 0.0f, Running(0.7f), now_us).target, 0.7f + moved, 1e-5f);
    EXPECT_NEAR(
      legs.Update(1, pose, 0.0f, Running(0.3f), now_us + 1000).target, 0.3f + moved, 1e-5f);
  }
}

// 傾きの指令は視点から見た向きなので、首の角度で脚ごとの目標が変わる
TEST(LegSuspension, EachLegReachesItsPosture)
{
  LegSuspension legs(Config());
  const PoseCommand pose = Pose(0.8f, 0.05f, 0.03f);
  const float neck_yaw = 0.6f;
  float expected[4];
  BodyPosture(Config().posture).Solve(0.8f, 0.05f, 0.03f, neck_yaw, expected);
  ASSERT_GT(std::fabs(expected[0] - expected[1]), 0.05f);
  for (int i = 0; i < 300; ++i) {
    for (int leg = 0; leg < 4; ++leg) {
      const JointOutput output = legs.Update(
        leg, pose, neck_yaw, Running(0.7f), START_US + i * ROUND_US + leg * 1000);
      if (i == 299) {
        EXPECT_EQ(output.target, expected[leg]) << leg;
      }
    }
  }
}

TEST(LegSuspension, LoadTorqueFollowsLinkage)
{
  const LegLinkage linkage(LINKAGE);
  for (const float angle : {0.2f, 0.7f, 1.3f}) {
    LegSuspension legs(Config());
    // 目標から離れていても、荷重の分は今の角度で決まる
    legs.Update(0, Pose(1.0f), 0.0f, Running(0.5f, true), START_US);
    const JointOutput output =
      legs.Update(0, Pose(1.0f), 0.0f, Running(angle), START_US + ROUND_US);
    EXPECT_NEAR(output.command.torque, 17.0f * linkage.DropJacobian(angle), 1e-5f) << angle;
    EXPECT_GT(output.command.torque, 0.1f);
    EXPECT_EQ(output.command.kp, 3.0f);
    EXPECT_EQ(output.command.kd, 0.15f);
    EXPECT_EQ(output.command.velocity, 0.0f);
  }
}

TEST(LegSuspension, AddsFrictionWhileMoving)
{
  const LegLinkage linkage(LINKAGE);
  LegSuspension legs(Config());
  JointStatus status = Running(0.7f, true);
  status.state.velocity = -1.0f;
  const JointOutput output = legs.Update(0, PoseCommand(), 0.0f, status, START_US);
  EXPECT_NEAR(output.command.torque, 17.0f * linkage.DropJacobian(0.7f) - 0.08f, 1e-5f);
}

TEST(LegSuspension, SkippedSlotsDoNotJump)
{
  LegSuspension legs(Config());
  legs.Update(0, Pose(1.0f), 0.0f, Running(0.3f, true), START_US);
  JointStatus stale = Running(0.3f);
  stale.stale = true;
  for (int i = 1; i < 250; ++i) {
    legs.Update(0, Pose(1.0f), 0.0f, stale, START_US + i * ROUND_US);
  }
  const JointOutput output =
    legs.Update(0, Pose(1.0f), 0.0f, Running(0.3f), START_US + 1000000);
  EXPECT_NEAR(output.target, 0.5f, 1e-5f);
}

TEST(LegSuspension, KeepsStepAfterHours)
{
  LegSuspension legs(Config());
  const int64_t late_us = 7200000000;
  legs.Update(0, Pose(1.0f), 0.0f, Running(0.3f, true), late_us);
  for (int i = 1; i <= 20; ++i) {
    EXPECT_NEAR(
      legs.Update(0, Pose(1.0f), 0.0f, Running(0.3f), late_us + i * 1000).target,
      0.3f + 0.004f * static_cast<float>(i), 1e-5f);
  }
}

TEST(LegSuspension, IsValidChecksConfig)
{
  const auto valid = [](void (* change)(LegSuspensionConfig &)) {
      LegSuspensionConfig config = Config();
      change(config);
      return LegSuspension(config).IsValid();
    };
  EXPECT_TRUE(valid([](LegSuspensionConfig &) {}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.posture.drop_max = c.posture.drop_min;}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.posture.tilt_radius = -0.1f;}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.posture.leg_azimuth[3] = NAN;}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.posture.linkage.theta_max = 0.0f;}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.posture.linkage.coupler_length = 0.001f;}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.damper.kp = -1.0f;}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.damper.kd = -1.0f;}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.damper.friction_ff = -0.1f;}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.damper.velocity_tau = -0.1f;}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.damper.ramp_rate = 0.0f;}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.load_force = -1.0f;}));
  EXPECT_FALSE(valid([](LegSuspensionConfig & c) {c.dt_max_s = 0.0f;}));
  EXPECT_TRUE(valid([](LegSuspensionConfig & c) {c.load_force = 0.0f;}));
}
}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
