#include <algorithm>
#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "rabcl/controller/omni_chassis.hpp"
#include "rabcl/controller/omni_drive.hpp"
#include "rabcl/utils/joint.hpp"

namespace rabcl
{
namespace
{
constexpr int64_t START_US = 1000000;
constexpr int64_t SLOT_US = 1000;
constexpr double WHEEL_D = 0.075;
constexpr double BODY_D = 0.328;
constexpr float SPIN = 4.0f;

OmniChassisConfig Config()
{
  return {WHEEL_D, BODY_D, -1.0f, 1.0f, 3.0f, SPIN, 30.0f, 60.0f, 0.05f};
}

ChassisCommand Command(float vx, float vy, float wz = 0.0f, bool spin = false)
{
  ChassisCommand command;
  command.vx = vx;
  command.vy = vy;
  command.wz = wz;
  command.spin = spin;
  return command;
}

struct BodyVel
{
  double x;
  double y;
  double z;  // OmniDrive の符号（指令の wz × rot_sign）
};

// 4 輪の速度から、車体の動きに戻す
BodyVel ToBody(const WheelSpeeds & speeds)
{
  const OmniDrive drive(WHEEL_D, BODY_D);
  BodyVel body;
  drive.CalcBodyVel(
    speeds.value[0], speeds.value[1], speeds.value[2], speeds.value[3], body.x, body.y, body.z);
  return body;
}

float MaxAbs(const WheelSpeeds & speeds)
{
  float max = 0.0f;
  for (const float v : speeds.value) {
    max = std::max(max, std::fabs(v));
  }
  return max;
}

const WheelSpeeds TEN = {{10.0f, 10.0f, 10.0f, 10.0f}};
const WheelSpeeds ZERO = {{0.0f, 0.0f, 0.0f, 0.0f}};

// フィードバックが 1 枚来た車輪。イネーブルは待たない
JointStatus Received()
{
  JointStatus status;
  status.rx_count = 1;
  return status;
}
const JointStatus READY = Received();
}  // namespace

// 送らない間は、ほかの車輪の経過時間も進めない
TEST(OmniChassis, SkipsWithoutFreshFeedback)
{
  OmniChassis chassis(Config());
  chassis.SetMode(false, true);
  chassis.Update(0, TEN, READY, START_US);
  JointStatus stale = READY;
  stale.stale = true;
  EXPECT_EQ(chassis.Update(0, TEN, JointStatus(), START_US + SLOT_US).action, JointAction::SKIP);
  EXPECT_EQ(chassis.Update(0, TEN, stale, START_US + SLOT_US).action, JointAction::SKIP);
  const JointOutput output = chassis.Update(0, TEN, READY, START_US + 2 * SLOT_US);
  EXPECT_EQ(output.action, JointAction::COMMAND);
  EXPECT_NEAR(output.target, 0.12f, 1e-5f);
}

// 止めた車輪は、途絶中でもディセーブル。ほかの車輪は動かし続ける
TEST(OmniChassis, TrippedAlwaysDisables)
{
  OmniChassis chassis(Config());
  chassis.SetMode(false, true);
  chassis.Update(0, TEN, READY, START_US);
  JointStatus tripped = READY;
  tripped.tripped = true;
  EXPECT_EQ(chassis.Update(1, TEN, tripped, START_US + SLOT_US).action, JointAction::DISABLE);
  tripped.stale = true;
  EXPECT_EQ(chassis.Update(1, TEN, tripped, START_US + SLOT_US).action, JointAction::DISABLE);
  EXPECT_EQ(chassis.Update(0, TEN, READY, START_US + SLOT_US).action, JointAction::COMMAND);
}

TEST(OmniChassis, DistributesCommand)
{
  const OmniChassis chassis(Config());
  const BodyVel body = ToBody(chassis.Distribute(Command(0.3f, -0.2f, 1.0f), 0.0f));
  EXPECT_NEAR(body.x, 0.3, 1e-5);
  EXPECT_NEAR(body.y, -0.2, 1e-5);
  EXPECT_NEAR(body.z, -1.0, 1e-5);
  EXPECT_EQ(MaxAbs(chassis.Distribute(ChassisCommand(), 0.0f)), 0.0f);
}

TEST(OmniChassis, LimitsDiagonalByNorm)
{
  const OmniChassis chassis(Config());
  const BodyVel body = ToBody(chassis.Distribute(Command(1.0f, 1.0f), 0.0f));
  EXPECT_NEAR(body.x, std::sqrt(0.5), 1e-5);
  EXPECT_NEAR(body.y, std::sqrt(0.5), 1e-5);
}

TEST(OmniChassis, KeepsRotationWhenSaturated)
{
  const OmniChassis chassis(Config());
  const WheelSpeeds speeds = chassis.Distribute(Command(1.0f, 0.0f, 0.0f, true), 0.3f);
  EXPECT_NEAR(MaxAbs(speeds), 30.0f, 1e-4f);
  const BodyVel body = ToBody(speeds);
  EXPECT_NEAR(body.z, -SPIN, 1e-5);
  // 並進は、向きを保って小さくなる
  EXPECT_NEAR(std::atan2(body.y, body.x), 0.3, 1e-5);
  EXPECT_GT(std::hypot(body.x, body.y), 0.3);
  EXPECT_LT(std::hypot(body.x, body.y), 0.8);
}

// 旋回だけで車輪の上限を超えるなら、上限で回り、並進はしない
TEST(OmniChassis, RotationAloneStopsAtWheelLimit)
{
  OmniChassisConfig config = Config();
  config.wheel_vel_max = 10.0f;
  const OmniChassis chassis(config);
  const WheelSpeeds speeds = chassis.Distribute(Command(1.0f, 0.0f, 0.0f, true), 0.0f);
  for (const float v : speeds.value) {
    EXPECT_NEAR(v, -10.0f, 1e-5f);
  }
}

TEST(OmniChassis, SpinAddsToTurn)
{
  const OmniChassis chassis(Config());
  OmniChassisConfig wide_config = Config();
  wide_config.wheel_vel_max = 100.0f;
  const OmniChassis wide(wide_config);
  EXPECT_NEAR(ToBody(chassis.Distribute(Command(0.0f, 0.0f, 5.0f), 0.0f)).z, -3.0, 1e-5);
  EXPECT_NEAR(ToBody(chassis.Distribute(Command(0.0f, 0.0f, -5.0f), 0.0f)).z, 3.0, 1e-5);
  EXPECT_NEAR(ToBody(wide.Distribute(Command(0.0f, 0.0f, 5.0f, true), 0.0f)).z, -7.0, 1e-5);
  EXPECT_NEAR(ToBody(wide.Distribute(Command(0.0f, 0.0f, -5.0f, true), 0.0f)).z, -1.0, 1e-5);
}

TEST(OmniChassis, FollowsView)
{
  const OmniChassis chassis(Config());
  const BodyVel body =
    ToBody(chassis.Distribute(Command(0.5f, 0.0f), static_cast<float>(M_PI) / 2.0f));
  EXPECT_NEAR(body.x, 0.0, 1e-5);
  EXPECT_NEAR(body.y, 0.5, 1e-5);
}

TEST(OmniChassis, OutputsEachWheel)
{
  OmniChassisConfig config = Config();
  config.wheel_accel_max = 0.0f;  // すぐ目標に着く
  OmniChassis chassis(config);
  chassis.SetMode(false, true);
  const WheelSpeeds goal = {{1.0f, -2.0f, 3.0f, -4.0f}};
  for (int i = 0; i < 4; ++i) {
    const JointOutput output = chassis.Update(i, goal, READY, START_US + i * SLOT_US);
    EXPECT_EQ(output.action, JointAction::COMMAND);
    EXPECT_EQ(output.command.velocity, goal.value[i]);
    EXPECT_EQ(output.target, goal.value[i]);
  }
}

TEST(OmniChassis, SkipsUnknownWheel)
{
  OmniChassis chassis(Config());
  chassis.SetMode(false, true);
  chassis.Update(0, TEN, READY, START_US);
  EXPECT_EQ(chassis.Update(-1, TEN, READY, START_US + SLOT_US).action, JointAction::SKIP);
  EXPECT_EQ(chassis.Update(4, TEN, READY, START_US + SLOT_US).action, JointAction::SKIP);
  EXPECT_NEAR(chassis.Update(0, TEN, READY, START_US + 2 * SLOT_US).target, 0.12f, 1e-5f);
}

TEST(OmniChassis, SharesElapsedTimeOverWheels)
{
  OmniChassis chassis(Config());
  chassis.SetMode(false, true);
  chassis.Update(3, TEN, READY, START_US);
  JointOutput output;
  for (int i = 0; i < 4; ++i) {
    output = chassis.Update(i, TEN, READY, START_US + (i + 1) * SLOT_US);
    EXPECT_NEAR(output.target, 0.06f * static_cast<float>(i + 1), 1e-5f) << i;
  }
}

TEST(OmniChassis, FirstCallDoesNotJump)
{
  OmniChassis chassis(Config());
  chassis.SetMode(false, true);
  EXPECT_EQ(chassis.Update(0, TEN, READY, START_US).target, 0.0f);
}

TEST(OmniChassis, GapDoesNotJump)
{
  OmniChassis chassis(Config());
  chassis.SetMode(false, true);
  chassis.Update(0, TEN, READY, START_US);
  EXPECT_NEAR(chassis.Update(0, TEN, READY, START_US + 1000000).target, 3.0f, 1e-5f);
}

TEST(OmniChassis, KeepsStepAfterHours)
{
  OmniChassis chassis(Config());
  chassis.SetMode(false, true);
  const int64_t late_us = 7200000000;
  chassis.Update(0, TEN, READY, late_us);
  for (int i = 1; i <= 20; ++i) {
    EXPECT_NEAR(
      chassis.Update(0, TEN, READY, late_us + i * SLOT_US).target, 0.06f * static_cast<float>(i),
        1e-5f);
  }
}

TEST(OmniChassis, TracksYawUntilSettled)
{
  OmniChassis chassis(Config());
  const WheelSpeeds spinning = chassis.Distribute(Command(0.0f, 0.0f, 0.0f, true), 0.0f);
  int64_t now_us = START_US;
  chassis.SetMode(false, true);
  EXPECT_FALSE(chassis.IsTrackingYaw());

  chassis.SetMode(true, true);
  EXPECT_TRUE(chassis.IsTrackingYaw());
  for (int i = 0; i < 500; ++i) {
    chassis.Update(i % 4, spinning, READY, now_us += SLOT_US);
  }
  EXPECT_NEAR(chassis.GetYawRate(), SPIN, 1e-4f);

  // 切った直後は、まだ回っている
  chassis.SetMode(false, true);
  for (int i = 0; i < 100; ++i) {
    chassis.Update(i % 4, ZERO, READY, now_us += SLOT_US);
  }
  EXPECT_TRUE(chassis.IsTrackingYaw());
  EXPECT_GT(chassis.GetYawRate(), 1.0f);
  for (int i = 0; i < 300; ++i) {
    chassis.Update(i % 4, ZERO, READY, now_us += SLOT_US);
  }
  EXPECT_FALSE(chassis.IsTrackingYaw());
  EXPECT_EQ(chassis.GetYawRate(), 0.0f);
}

// 普通の旋回では、胴体が回っていても 0（首を胴体と一緒に回す）
TEST(OmniChassis, DoesNotTrackNormalTurn)
{
  OmniChassis chassis(Config());
  chassis.SetMode(false, true);
  const WheelSpeeds turning = chassis.Distribute(Command(0.0f, 0.0f, 2.0f), 0.0f);
  float speed = 0.0f;
  for (int i = 0; i < 500; ++i) {
    speed = chassis.Update(i % 4, turning, READY, START_US + i * SLOT_US).target;
  }
  EXPECT_LT(speed, -5.0f);
  EXPECT_FALSE(chassis.IsTrackingYaw());
  EXPECT_EQ(chassis.GetYawRate(), 0.0f);
}

TEST(OmniChassis, ResetsWhenUnpowered)
{
  OmniChassis chassis(Config());
  int64_t now_us = START_US;
  chassis.SetMode(true, true);
  for (int i = 0; i < 500; ++i) {
    chassis.Update(i % 4, TEN, READY, now_us += SLOT_US);
  }
  chassis.SetMode(false, false);
  EXPECT_FALSE(chassis.IsTrackingYaw());
  EXPECT_EQ(chassis.GetYawRate(), 0.0f);
  chassis.SetMode(false, true);
  EXPECT_NEAR(chassis.Update(0, TEN, READY, now_us += SLOT_US).target, 0.06f, 1e-5f);
}

TEST(OmniChassis, IsValidChecksConfig)
{
  const auto valid = [](void (* change)(OmniChassisConfig &)) {
      OmniChassisConfig config = Config();
      change(config);
      return OmniChassis(config).IsValid();
    };
  EXPECT_TRUE(valid([](OmniChassisConfig &) {}));
  EXPECT_FALSE(valid([](OmniChassisConfig & c) {c.wheel_d = 0.0;}));
  EXPECT_FALSE(valid([](OmniChassisConfig & c) {c.body_d = 0.0;}));
  EXPECT_FALSE(valid([](OmniChassisConfig & c) {c.rot_sign = 0.0f;}));
  EXPECT_FALSE(valid([](OmniChassisConfig & c) {c.chassis_vel_max = 0.0f;}));
  EXPECT_FALSE(valid([](OmniChassisConfig & c) {c.chassis_rot_max = -1.0f;}));
  EXPECT_FALSE(valid([](OmniChassisConfig & c) {c.spin_speed = NAN;}));
  EXPECT_FALSE(valid([](OmniChassisConfig & c) {c.wheel_vel_max = 0.0f;}));
  EXPECT_FALSE(valid([](OmniChassisConfig & c) {c.wheel_accel_max = NAN;}));
  EXPECT_FALSE(valid([](OmniChassisConfig & c) {c.dt_max_s = 0.0f;}));
  EXPECT_TRUE(valid([](OmniChassisConfig & c) {c.rot_sign = 1.0f;}));
  EXPECT_TRUE(valid([](OmniChassisConfig & c) {c.chassis_rot_max = 0.0f;}));
  EXPECT_TRUE(valid([](OmniChassisConfig & c) {c.wheel_accel_max = 0.0f;}));
}
}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
