#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "rabcl/controller/neck_controller.hpp"
#include "rabcl/utils/joint.hpp"

namespace rabcl
{
namespace
{
constexpr int64_t START_US = 1000000;
constexpr int64_t SLOT_US = 1000;  // 1 kHz

NeckConfig Config()
{
  NeckConfig config = {};
  config.yaw_pid = {3000.0f, 10000.0f, 600.0f, 800.0f, 150.0f, 0.2f, 0.003f, 0.05f};
  config.yaw_ramp_rate = 10.0f;
  config.yaw_settle_count = 3;
  config.pitch_min = -0.25f;
  config.pitch_max = 0.5f;
  config.pitch_gravity_ff = 0.0f;
  config.dt_max_s = 0.05f;
  return config;
}

// 積分だけの PID。積もった量が、そのままトルクになる
NeckConfig IntegralOnly()
{
  NeckConfig config = Config();
  config.yaw_pid.kp = 0.0f;
  config.yaw_pid.kd = 0.0f;
  return config;
}

YawTarget View(float angle, float kp = 3000.0f, float kd = 600.0f)
{
  YawTarget target;
  target.present = true;
  target.angle = angle;
  target.kp = kp;
  target.kd = kd;
  return target;
}

PitchTarget PitchView(float angle)
{
  PitchTarget target;
  target.present = true;
  target.angle = angle;
  target.kp = 8.0f;
  target.kd = 0.4f;
  return target;
}

JointStatus Running(float position, uint32_t fresh_count = 100)
{
  JointStatus status;
  status.state.position = position;
  status.state.enabled = true;
  status.rx_count = fresh_count;
  status.fresh_count = fresh_count;
  return status;
}

JointStatus Stale(float position)
{
  JointStatus status = Running(position);
  status.stale = true;
  status.state.enabled = false;
  return status;
}
}  // namespace

// --- Yaw ---

TEST(NeckController, YawSkipsBeforeFirstFeedback)
{
  NeckController neck(Config());
  EXPECT_EQ(neck.UpdateYaw(View(1.0f), {}, JointStatus(), START_US).action, JointAction::SKIP);
}

// 電源を入れた直後の角度（ここでは -1.856）は当てにならない
TEST(NeckController, YawWaitsForSettle)
{
  NeckController neck(Config());
  EXPECT_EQ(
    neck.UpdateYaw(View(1.0f), {}, Running(-1.856f, 1), START_US).action, JointAction::IDLE);
  EXPECT_EQ(
    neck.UpdateYaw(View(1.0f), {}, Running(-1.856f, 2), START_US + SLOT_US).action,
    JointAction::IDLE);
  const JointOutput output =
    neck.UpdateYaw(View(1.0f), {}, Running(0.4f, 3), START_US + 2 * SLOT_US);
  EXPECT_EQ(output.action, JointAction::COMMAND);
  EXPECT_EQ(output.target, 0.4f);
  EXPECT_EQ(output.command.torque, 0.0f);
}

// 電源が入り直したあとも、枚数を数え直して待つ（起動からの枚数では数えない）
TEST(NeckController, YawWaitsForSettleAfterPowerReturns)
{
  NeckController neck(Config());
  neck.UpdateYaw(View(1.0f), {}, Running(0.5f, 1000), START_US);
  neck.UpdateYaw(View(1.0f), {}, Stale(0.5f), START_US + SLOT_US);
  JointStatus status = Running(-1.856f, 1);
  status.rx_count = 1001;
  EXPECT_EQ(
    neck.UpdateYaw(View(1.0f), {}, status, START_US + 2 * SLOT_US).action, JointAction::IDLE);
  status.rx_count = 1002;
  status.fresh_count = 2;
  EXPECT_EQ(
    neck.UpdateYaw(View(1.0f), {}, status, START_US + 3 * SLOT_US).action, JointAction::IDLE);
  status = Running(0.4f, 3);
  status.rx_count = 1003;
  const JointOutput output = neck.UpdateYaw(View(1.0f), {}, status, START_US + 4 * SLOT_US);
  EXPECT_EQ(output.action, JointAction::COMMAND);
  EXPECT_EQ(output.target, 0.4f);
}

// 止めた関節は、フィードバックの前でも、途絶中でも、目標が無くても、ディセーブル
TEST(NeckController, TrippedAlwaysDisables)
{
  NeckController neck(Config());
  JointStatus none;
  for (JointStatus status : {Running(0.0f), Stale(0.0f), none}) {
    status.tripped = true;
    EXPECT_EQ(neck.UpdateYaw(View(1.0f), {}, status, START_US).action, JointAction::DISABLE);
    EXPECT_EQ(neck.UpdateYaw(YawTarget(), {}, status, START_US).action, JointAction::DISABLE);
    EXPECT_EQ(neck.UpdatePitch(PitchView(0.1f), {}, status).action, JointAction::DISABLE);
    EXPECT_EQ(neck.UpdatePitch(PitchTarget(), {}, status).action, JointAction::DISABLE);
  }
}

TEST(NeckController, YawSkipsWhenStale)
{
  NeckController neck(IntegralOnly());
  const YawTarget view = View(0.1f, 0.0f, 0.0f);
  int64_t now_us = START_US;
  JointOutput output;
  for (int i = 0; i < 100; ++i) {
    output = neck.UpdateYaw(view, {}, Running(0.0f), now_us += SLOT_US);
  }
  ASSERT_GT(output.command.torque, 50.0f);

  EXPECT_EQ(neck.UpdateYaw(view, {}, Stale(0.0f), now_us += SLOT_US).action, JointAction::SKIP);

  // 首が手で動かされたあとに戻った。積分も、前の目標も残らない
  for (uint32_t fresh = 1; fresh <= 2; ++fresh) {
    output = neck.UpdateYaw(view, {}, Running(-0.7f, fresh), now_us += SLOT_US);
    EXPECT_EQ(output.action, JointAction::IDLE);
  }
  output = neck.UpdateYaw(view, {}, Running(-0.7f, 3), now_us += SLOT_US);
  EXPECT_EQ(output.action, JointAction::COMMAND);
  EXPECT_EQ(output.target, -0.7f);
  EXPECT_EQ(output.command.torque, 0.0f);
}

// 途絶のあと、呼ばれないうちにフィードバックがそろっていても、今の角度から始める
TEST(NeckController, YawRestartsAfterStaleEvenIfAlreadySettled)
{
  NeckController neck(Config());
  neck.UpdateYaw(View(0.0f), {}, Running(0.0f), START_US);
  neck.UpdateYaw(View(0.0f), {}, Stale(0.0f), START_US + SLOT_US);
  const JointOutput output =
    neck.UpdateYaw(View(0.0f), {}, Running(-0.7f, 50), START_US + 2 * SLOT_US);
  EXPECT_EQ(output.action, JointAction::COMMAND);
  EXPECT_EQ(output.target, -0.7f);
  EXPECT_EQ(output.command.torque, 0.0f);
}

TEST(NeckController, YawIdlesWithoutTarget)
{
  NeckController neck(Config());
  EXPECT_EQ(neck.UpdateYaw(YawTarget(), {}, Running(0.0f), START_US).action, JointAction::IDLE);
  EXPECT_EQ(
    neck.UpdateYaw(YawTarget(), {}, Running(0.4f), START_US + SLOT_US).action, JointAction::IDLE);
  const JointOutput output =
    neck.UpdateYaw(View(1.0f), {}, Running(0.4f), START_US + 2 * SLOT_US);
  EXPECT_EQ(output.action, JointAction::COMMAND);
  EXPECT_NEAR(output.target, 0.41f, 1e-5f);  // 待っていた間の最後の角度から、1 枠分
}

// 目標が消えたら、積分も捨てる
TEST(NeckController, YawDropsIntegralWithoutTarget)
{
  NeckController neck(IntegralOnly());
  int64_t now_us = START_US;
  JointOutput output;
  for (int i = 0; i < 100; ++i) {
    output = neck.UpdateYaw(View(0.1f, 0.0f, 0.0f), {}, Running(0.0f), now_us += SLOT_US);
  }
  ASSERT_GT(output.command.torque, 50.0f);
  neck.UpdateYaw(YawTarget(), {}, Running(0.0f), now_us += SLOT_US);
  output = neck.UpdateYaw(View(0.0f, 0.0f, 0.0f), {}, Running(0.0f), now_us += SLOT_US);
  EXPECT_EQ(output.command.torque, 0.0f);
}

TEST(NeckController, YawRampsToGoal)
{
  NeckController neck(Config());
  BodyMotion body;
  body.attitude.yaw = 0.2f;
  JointOutput output = neck.UpdateYaw(View(0.5f), body, Running(0.0f), START_US);
  EXPECT_EQ(output.target, 0.0f);
  for (int i = 1; i <= 29; ++i) {
    output = neck.UpdateYaw(View(0.5f), body, Running(0.0f), START_US + i * SLOT_US);
    EXPECT_NEAR(output.target, 0.01f * static_cast<float>(i), 1e-5f) << i;
  }
  for (int i = 30; i <= 40; ++i) {
    output = neck.UpdateYaw(View(0.5f), body, Running(0.0f), START_US + i * SLOT_US);
  }
  EXPECT_NEAR(output.target, 0.3f, 1e-5f);
}

TEST(NeckController, YawTakesShortWayAcrossPi)
{
  NeckController neck(Config());
  neck.UpdateYaw(View(-3.0f), {}, Running(3.0f), START_US);
  JointOutput output = neck.UpdateYaw(View(-3.0f), {}, Running(3.0f), START_US + SLOT_US);
  EXPECT_NEAR(output.target, 3.01f, 1e-5f);
  for (int i = 2; i <= 40; ++i) {
    output = neck.UpdateYaw(View(-3.0f), {}, Running(3.0f), START_US + i * SLOT_US);
    EXPECT_LE(std::fabs(output.target), static_cast<float>(M_PI) + 1e-5f) << i;
  }
  EXPECT_NEAR(output.target, -3.0f, 1e-5f);
}

TEST(NeckController, YawRateIsOppositeToBody)
{
  NeckConfig config = Config();
  config.yaw_pid.ki = 0.0f;
  NeckController neck(config);
  BodyMotion body;
  body.yaw_rate = 2.0f;
  YawTarget view = View(0.0f, 0.0f, 100.0f);
  EXPECT_NEAR(
    neck.UpdateYaw(view, body, Running(0.0f), START_US).command.torque, -200.0f, 1e-3f);
  view.rate = 2.0f;
  EXPECT_NEAR(
    neck.UpdateYaw(view, body, Running(0.0f), START_US + SLOT_US).command.torque, 0.0f, 1e-3f);
}

// 首が動いていれば、D 項が止める向きに効く
TEST(NeckController, YawUsesMeasuredVelocity)
{
  NeckController neck(Config());
  JointStatus yaw = Running(0.0f);
  yaw.state.velocity = 0.5f;
  EXPECT_NEAR(
    neck.UpdateYaw(View(0.0f, 3000.0f, 600.0f), {}, yaw, START_US).command.torque, -300.0f, 1e-3f);
}

TEST(NeckController, YawClampsLongGap)
{
  NeckController neck(Config());
  neck.UpdateYaw(View(2.0f), {}, Running(0.0f), START_US);
  const JointOutput output = neck.UpdateYaw(View(2.0f), {}, Running(0.0f), START_US + 1000000);
  EXPECT_NEAR(output.target, 0.5f, 1e-5f);
}

// 時刻を float の秒にしてから引くと、数時間後には 1 ms の差が出なくなる
TEST(NeckController, YawKeepsStepAfterHours)
{
  NeckController neck(Config());
  const int64_t late_us = 7200000000;
  neck.UpdateYaw(View(2.0f), {}, Running(0.0f), late_us);
  float last = 0.0f;
  for (int i = 1; i <= 20; ++i) {
    const JointOutput output =
      neck.UpdateYaw(View(2.0f), {}, Running(0.0f), late_us + i * SLOT_US);
    EXPECT_NEAR(output.target - last, 0.01f, 1e-5f) << i;
    last = output.target;
  }
}

TEST(NeckController, GainChangeKeepsIntegral)
{
  NeckController neck(IntegralOnly());
  int64_t now_us = START_US;
  JointOutput output;
  for (int i = 0; i < 100; ++i) {
    output = neck.UpdateYaw(View(0.1f, 0.0f, 0.0f), {}, Running(0.0f), now_us += SLOT_US);
  }
  const float integral = output.command.torque;
  ASSERT_GT(integral, 50.0f);
  // 同じ時刻なので、積分は進まない
  output = neck.UpdateYaw(View(0.1f, 1000.0f, 0.0f), {}, Running(0.0f), now_us);
  EXPECT_NEAR(output.command.torque, integral + 100.0f, 1e-2f);
}

// --- Pitch ---

TEST(NeckController, PitchCommand)
{
  NeckConfig config = Config();
  config.pitch_gravity_ff = 2.0f;
  const NeckController neck(config);
  const JointOutput output = neck.UpdatePitch(PitchView(0.3f), {5.0f, 0.1f, 5.0f}, Running(0.4f));
  EXPECT_EQ(output.action, JointAction::COMMAND);
  EXPECT_NEAR(output.command.position, 0.2f, 1e-6f);
  EXPECT_EQ(output.target, output.command.position);
  EXPECT_EQ(output.command.velocity, 0.0f);
  EXPECT_EQ(output.command.kp, 8.0f);
  EXPECT_EQ(output.command.kd, 0.4f);
  EXPECT_NEAR(output.command.torque, 2.0f * std::sin(0.4f), 1e-6f);  // 目標ではなく、今の角度で
}

TEST(NeckController, PitchClampsToRange)
{
  const NeckController neck(Config());
  EXPECT_EQ(neck.UpdatePitch(PitchView(-1.0f), {}, Running(0.0f)).command.position, -0.25f);
  EXPECT_EQ(neck.UpdatePitch(PitchView(1.0f), {}, Running(0.0f)).command.position, 0.5f);
  // 可動域は関節角に掛ける。視点 0.6 は範囲の外だが、胴体が 0.2 なら関節角は 0.4
  EXPECT_NEAR(
    neck.UpdatePitch(PitchView(0.6f), {0.0f, 0.2f, 0.0f}, Running(0.0f)).command.position,
    0.4f, 1e-6f);
}

TEST(NeckController, PitchSkipsUntilEnabled)
{
  const NeckController neck(Config());
  JointStatus disabled = Running(0.0f);
  disabled.state.enabled = false;
  EXPECT_EQ(neck.UpdatePitch(PitchView(0.1f), {}, disabled).action, JointAction::SKIP);
  JointStatus stale = Running(0.0f);
  stale.stale = true;
  EXPECT_EQ(neck.UpdatePitch(PitchView(0.1f), {}, stale).action, JointAction::SKIP);
  EXPECT_EQ(neck.UpdatePitch(PitchView(0.1f), {}, Running(0.0f, 0)).action, JointAction::SKIP);
  // 目標が無くても、イネーブルの前は送らない
  EXPECT_EQ(neck.UpdatePitch(PitchTarget(), {}, disabled).action, JointAction::SKIP);
}

TEST(NeckController, PitchIdlesWithoutTarget)
{
  const NeckController neck(Config());
  EXPECT_EQ(neck.UpdatePitch(PitchTarget(), {}, Running(0.0f)).action, JointAction::IDLE);
}

TEST(NeckController, IsValidChecksConfig)
{
  const auto valid = [](void (* change)(NeckConfig &)) {
      NeckConfig config = Config();
      change(config);
      return NeckController(config).IsValid();
    };
  EXPECT_TRUE(valid([](NeckConfig &) {}));
  EXPECT_FALSE(valid([](NeckConfig & c) {c.yaw_pid.output_max = 0.0f;}));
  EXPECT_FALSE(valid([](NeckConfig & c) {c.yaw_pid.integral_max = -1.0f;}));
  EXPECT_FALSE(valid([](NeckConfig & c) {c.yaw_ramp_rate = 0.0f;}));
  EXPECT_FALSE(valid([](NeckConfig & c) {c.pitch_min = c.pitch_max;}));
  EXPECT_FALSE(valid([](NeckConfig & c) {c.pitch_max = NAN;}));
  EXPECT_FALSE(valid([](NeckConfig & c) {c.pitch_gravity_ff = NAN;}));
  EXPECT_FALSE(valid([](NeckConfig & c) {c.dt_max_s = 0.0f;}));
  EXPECT_TRUE(valid([](NeckConfig & c) {c.yaw_pid.integral_max = 0.0f;}));
}
}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
