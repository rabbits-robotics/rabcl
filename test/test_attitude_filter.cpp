#include <gtest/gtest.h>
#include <cmath>
#include "rabcl/controller/attitude_filter.hpp"

namespace rabcl
{

namespace
{

constexpr float PI = 3.14159265358979f;
constexpr float DEG = PI / 180.0f;
constexpr float G = 9.80665f;
constexpr float DT = 0.001f;
const float ZERO[3] = {0.0f, 0.0f, 0.0f};

struct Vec3
{
  float v[3];
};

// その傾き（roll, pitch [rad]）で止まっているときの加速度 [m/s^2]。上向きに +1 g
Vec3 Up(float roll, float pitch, float scale = 1.0f)
{
  return {{
    -std::sin(pitch) * G * scale,
    std::sin(roll) * std::cos(pitch) * G * scale,
    std::cos(roll) * std::cos(pitch) * G * scale}};
}

void Advance(
  AttitudeFilter & filter, const float gyro[3], const Vec3 & accel, float dt,
  float seconds)
{
  const int steps = static_cast<int>(std::lround(seconds / dt));
  for (int i = 0; i < steps; ++i) {
    filter.Update(gyro, accel.v, dt);
  }
}

// 水平で初期化したフィルタ
AttitudeFilter Level(float time_constant_s)
{
  AttitudeFilter filter(time_constant_s);
  filter.Update(ZERO, Up(0.0f, 0.0f).v, DT);
  return filter;
}

bool IsFinite(const Attitude & a)
{
  return std::isfinite(a.roll) && std::isfinite(a.pitch) && std::isfinite(a.yaw);
}

}  // namespace

TEST(AttitudeFilterInit, BeforeInitReturnsZero)
{
  AttitudeFilter filter(0.5f);
  EXPECT_FALSE(filter.IsInitialized());
  const Attitude a = filter.Get();
  EXPECT_FLOAT_EQ(a.roll, 0.0f);
  EXPECT_FLOAT_EQ(a.pitch, 0.0f);
  EXPECT_FLOAT_EQ(a.yaw, 0.0f);
}

TEST(AttitudeFilterInit, FromFirstAccel)
{
  AttitudeFilter roll_filter(0.5f);
  roll_filter.Update(ZERO, Up(20.0f * DEG, 0.0f).v, DT);
  EXPECT_TRUE(roll_filter.IsInitialized());
  EXPECT_NEAR(roll_filter.Get().roll, 20.0f * DEG, 0.01f * DEG);
  EXPECT_NEAR(roll_filter.Get().pitch, 0.0f, 0.01f * DEG);
  EXPECT_NEAR(roll_filter.Get().yaw, 0.0f, 0.01f * DEG);

  AttitudeFilter pitch_filter(0.5f);
  pitch_filter.Update(ZERO, Up(0.0f, 20.0f * DEG).v, DT);
  EXPECT_NEAR(pitch_filter.Get().roll, 0.0f, 0.01f * DEG);
  EXPECT_NEAR(pitch_filter.Get().pitch, 20.0f * DEG, 0.01f * DEG);
  EXPECT_NEAR(pitch_filter.Get().yaw, 0.0f, 0.01f * DEG);
}

TEST(AttitudeFilterInit, WaitsForPlausibleAccel)
{
  AttitudeFilter filter(0.5f);
  filter.Update(ZERO, Up(0.3f, 0.0f, 0.4f).v, DT);
  EXPECT_FALSE(filter.IsInitialized());
  filter.Update(ZERO, Up(0.3f, 0.0f, 1.6f).v, DT);
  EXPECT_FALSE(filter.IsInitialized());
  filter.Update(ZERO, ZERO, DT);
  EXPECT_FALSE(filter.IsInitialized());
  EXPECT_FLOAT_EQ(filter.Get().roll, 0.0f);
  filter.Update(ZERO, Up(0.3f, 0.0f, 1.0f).v, DT);
  EXPECT_TRUE(filter.IsInitialized());
  EXPECT_NEAR(filter.Get().roll, 0.3f, 1e-4f);
}

TEST(AttitudeFilterInit, IgnoresDt)
{
  AttitudeFilter filter(0.5f);
  filter.Update(ZERO, Up(20.0f * DEG, 0.0f).v, 0.0f);
  EXPECT_TRUE(filter.IsInitialized());
  EXPECT_NEAR(filter.Get().roll, 20.0f * DEG, 0.01f * DEG);
}

TEST(AttitudeFilterSign, Accel)
{
  // 右が下がる（Roll が正）と、加速度の y が正。前が下がる（Pitch が正）と、加速度の x が負
  AttitudeFilter roll_filter(0.5f);
  const float right_down[3] = {0.0f, 1.7f, 9.66f};
  roll_filter.Update(ZERO, right_down, DT);
  EXPECT_GT(roll_filter.Get().roll, 5.0f * DEG);

  AttitudeFilter pitch_filter(0.5f);
  const float nose_down[3] = {-1.7f, 0.0f, 9.66f};
  pitch_filter.Update(ZERO, nose_down, DT);
  EXPECT_GT(pitch_filter.Get().pitch, 5.0f * DEG);
}

TEST(AttitudeFilterSign, Gyro)
{
  const float rates[3][3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
  for (int axis = 0; axis < 3; ++axis) {
    AttitudeFilter filter = Level(0.0f);
    Advance(filter, rates[axis], Up(0.0f, 0.0f), DT, 0.1f);
    const Attitude a = filter.Get();
    EXPECT_NEAR(a.roll, axis == 0 ? 0.1f : 0.0f, 1e-3f) << "axis " << axis;
    EXPECT_NEAR(a.pitch, axis == 1 ? 0.1f : 0.0f, 1e-3f) << "axis " << axis;
    EXPECT_NEAR(a.yaw, axis == 2 ? 0.1f : 0.0f, 1e-3f) << "axis " << axis;
  }
}

TEST(AttitudeFilterIntegrate, Yaw)
{
  AttitudeFilter filter = Level(0.5f);
  const float gyro[3] = {0.0f, 0.0f, 1.0f};
  Advance(filter, gyro, Up(0.0f, 0.0f), DT, 0.5f);
  EXPECT_NEAR(filter.Get().yaw, 0.5f, 1e-3f);
  EXPECT_NEAR(filter.Get().roll, 0.0f, 1e-3f);
  EXPECT_NEAR(filter.Get().pitch, 0.0f, 1e-3f);
}

TEST(AttitudeFilterTimeConstant, Decay)
{
  // 時定数の時間で、ずれが 1/e になる。10° のずれなら、残り 3.68°（± 5 %）
  AttitudeFilter filter = Level(0.5f);
  Advance(filter, ZERO, Up(10.0f * DEG, 0.0f), DT, 0.5f);
  EXPECT_NEAR(filter.Get().roll, 6.32f * DEG, 0.19f * DEG);
}

TEST(AttitudeFilterTimeConstant, Set)
{
  AttitudeFilter filter = Level(0.5f);
  filter.SetTimeConstant(1.0f);
  Advance(filter, ZERO, Up(10.0f * DEG, 0.0f), DT, 1.0f);
  EXPECT_NEAR(filter.Get().roll, 6.32f * DEG, 0.19f * DEG);
}

TEST(AttitudeFilterBias, SteadyOffset)
{
  // 引かれていないバイアスは、傾きの一定のずれになる。sin(ずれ) ＝ バイアス × 時定数
  AttitudeFilter filter = Level(0.5f);
  const float gyro[3] = {0.05f, 0.0f, 0.0f};
  Advance(filter, gyro, Up(0.0f, 0.0f), DT, 5.0f);
  EXPECT_NEAR(filter.Get().roll, 1.43f * DEG, 0.14f * DEG);
  EXPECT_NEAR(filter.Get().pitch, 0.0f, 0.01f * DEG);
  EXPECT_NEAR(filter.Get().yaw, 0.0f, 0.01f * DEG);
}

TEST(AttitudeFilterBias, SetGyroBiasCancels)
{
  AttitudeFilter filter = Level(0.5f);
  const float gyro[3] = {0.05f, 0.0f, 0.0f};
  filter.SetGyroBias(gyro);
  Advance(filter, gyro, Up(0.0f, 0.0f), DT, 5.0f);
  EXPECT_NEAR(filter.Get().roll, 0.0f, 0.01f * DEG);
}

TEST(AttitudeFilterBias, YawDrifts)
{
  // 鉛直の軸まわりのバイアスは、加速度では直らず、そのまま Yaw の流れになる
  AttitudeFilter filter = Level(0.5f);
  const float gyro[3] = {0.0f, 0.0f, 0.01f};
  Advance(filter, gyro, Up(0.0f, 0.0f), DT, 10.0f);
  EXPECT_NEAR(filter.Get().yaw, 0.1f, 1e-3f);
  EXPECT_NEAR(filter.Get().roll, 0.0f, 0.01f * DEG);
  EXPECT_NEAR(filter.Get().pitch, 0.0f, 0.01f * DEG);
}

TEST(AttitudeFilterYaw, NotPulledBySingleAxisTilt)
{
  AttitudeFilter roll_filter = Level(0.5f);
  Advance(roll_filter, ZERO, Up(10.0f * DEG, 0.0f), DT, 5.0f);
  EXPECT_NEAR(roll_filter.Get().roll, 10.0f * DEG, 0.1f * DEG);
  EXPECT_NEAR(roll_filter.Get().yaw, 0.0f, 0.01f * DEG);

  AttitudeFilter pitch_filter = Level(0.5f);
  Advance(pitch_filter, ZERO, Up(0.0f, 10.0f * DEG), DT, 5.0f);
  EXPECT_NEAR(pitch_filter.Get().pitch, 10.0f * DEG, 0.1f * DEG);
  EXPECT_NEAR(pitch_filter.Get().yaw, 0.0f, 0.01f * DEG);
}

TEST(AttitudeFilterYaw, TwoAxisTilt)
{
  // 2 軸の傾きへ引き寄せると、Yaw の値（Z-Y-X の順の角度）は少し動く
  AttitudeFilter filter = Level(0.5f);
  Advance(filter, ZERO, Up(10.0f * DEG, 10.0f * DEG), DT, 10.0f);
  EXPECT_NEAR(filter.Get().roll, 10.0f * DEG, 0.1f * DEG);
  EXPECT_NEAR(filter.Get().pitch, 10.0f * DEG, 0.1f * DEG);
  EXPECT_LT(std::fabs(filter.Get().yaw), 2.0f * DEG);
}

TEST(AttitudeFilterGetRate, BiasRemoved)
{
  AttitudeFilter filter(0.5f);
  float rate[3] = {1.0f, 1.0f, 1.0f};
  filter.GetRate(rate);
  EXPECT_FLOAT_EQ(rate[0], 0.0f);
  EXPECT_FLOAT_EQ(rate[1], 0.0f);
  EXPECT_FLOAT_EQ(rate[2], 0.0f);

  const float gyro[3] = {0.1f, 0.2f, 0.3f};
  const float bias[3] = {0.01f, 0.02f, 0.03f};
  filter.SetGyroBias(bias);
  filter.Update(gyro, Up(0.0f, 0.0f).v, DT);
  filter.Update(gyro, Up(0.0f, 0.0f).v, DT);
  filter.GetRate(rate);
  EXPECT_NEAR(rate[0], 0.09f, 1e-6f);
  EXPECT_NEAR(rate[1], 0.18f, 1e-6f);
  EXPECT_NEAR(rate[2], 0.27f, 1e-6f);
}

TEST(AttitudeFilterGuard, ZeroAccelAfterInit)
{
  AttitudeFilter filter = Level(0.5f);
  const float gyro[3] = {0.0f, 0.0f, 1.0f};
  Advance(filter, gyro, {{0.0f, 0.0f, 0.0f}}, DT, 0.1f);
  EXPECT_TRUE(IsFinite(filter.Get()));
  EXPECT_NEAR(filter.Get().yaw, 0.1f, 1e-3f);
}

TEST(AttitudeFilterGuard, NonPositiveTimeConstant)
{
  for (float time_constant : {0.0f, -1.0f}) {
    AttitudeFilter filter = Level(time_constant);
    Advance(filter, ZERO, Up(10.0f * DEG, 0.0f), DT, 1.0f);
    EXPECT_TRUE(IsFinite(filter.Get()));
    EXPECT_NEAR(filter.Get().roll, 0.0f, 0.01f * DEG) << "time constant " << time_constant;
  }
}

TEST(AttitudeFilterGuard, NonPositiveDt)
{
  AttitudeFilter filter = Level(0.5f);
  const float gyro[3] = {1.0f, 1.0f, 1.0f};
  filter.Update(gyro, Up(10.0f * DEG, 0.0f).v, 0.0f);
  filter.Update(gyro, Up(10.0f * DEG, 0.0f).v, -0.001f);
  EXPECT_FLOAT_EQ(filter.Get().roll, 0.0f);
  EXPECT_FLOAT_EQ(filter.Get().pitch, 0.0f);
  EXPECT_FLOAT_EQ(filter.Get().yaw, 0.0f);
}

TEST(AttitudeFilterGuard, LargeDt)
{
  AttitudeFilter filter = Level(0.5f);
  const float gyro[3] = {0.0f, 0.0f, 1.0f};
  Advance(filter, gyro, Up(0.0f, 0.0f), 0.01f, 1.0f);
  EXPECT_TRUE(IsFinite(filter.Get()));
  EXPECT_NEAR(filter.Get().yaw, 1.0f, 1e-3f);
}

TEST(AttitudeFilterPeriod, SameAngleAt1kHzAnd100Hz)
{
  const float gyro[3] = {0.0f, 0.0f, 1.0f};
  AttitudeFilter fast = Level(0.0f);
  Advance(fast, gyro, Up(0.0f, 0.0f), 0.001f, 1.0f);
  AttitudeFilter slow = Level(0.0f);
  Advance(slow, gyro, Up(0.0f, 0.0f), 0.01f, 1.0f);
  EXPECT_NEAR(fast.Get().yaw, 1.0f, 1e-3f);
  EXPECT_NEAR(slow.Get().yaw, fast.Get().yaw, 1e-3f);
}

TEST(AttitudeFilterLong, StaysNormalized)
{
  AttitudeFilter filter = Level(0.0f);
  const float gyro[3] = {0.3f, -0.2f, 0.5f};
  for (int block = 0; block < 100; ++block) {
    Advance(filter, gyro, Up(0.0f, 0.0f), DT, 10.0f);
    ASSERT_TRUE(IsFinite(filter.Get())) << "block " << block;
  }
  // 長く回したあとも、加速度へ引き寄せて水平に戻る
  filter.SetTimeConstant(0.5f);
  Advance(filter, ZERO, Up(0.0f, 0.0f), DT, 20.0f);
  EXPECT_NEAR(filter.Get().roll, 0.0f, 0.1f * DEG);
  EXPECT_NEAR(filter.Get().pitch, 0.0f, 0.1f * DEG);
}

TEST(AttitudeFilterWrap, FullTurn)
{
  AttitudeFilter filter = Level(0.0f);
  const float gyro[3] = {0.0f, 0.0f, 1.0f};
  Advance(filter, gyro, Up(0.0f, 0.0f), DT, 2.0f * PI);
  EXPECT_GE(filter.Get().yaw, -PI);
  EXPECT_LE(filter.Get().yaw, PI);
  EXPECT_NEAR(filter.Get().yaw, 0.0f, 0.02f);
}

TEST(AttitudeFilterSingular, PitchNear90)
{
  for (float sign : {1.0f, -1.0f}) {
    AttitudeFilter filter(0.5f);
    filter.Update(ZERO, Up(0.0f, sign * 90.0f * DEG).v, DT);
    ASSERT_TRUE(filter.IsInitialized());
    EXPECT_NEAR(filter.Get().pitch, sign * 90.0f * DEG, 0.1f * DEG);
    const float gyro[3] = {0.5f, 0.5f, 0.5f};
    for (int i = 0; i < 1000; ++i) {
      filter.Update(gyro, Up(0.0f, sign * 90.0f * DEG).v, DT);
      ASSERT_TRUE(IsFinite(filter.Get())) << "step " << i;
    }
  }
}

TEST(AttitudeFilterSingular, RecoversFromPitch90)
{
  AttitudeFilter filter(0.5f);
  filter.Update(ZERO, Up(0.0f, 90.0f * DEG).v, DT);
  Advance(filter, ZERO, Up(0.0f, 0.0f), DT, 5.0f);
  EXPECT_NEAR(filter.Get().roll, 0.0f, 0.1f * DEG);
  EXPECT_NEAR(filter.Get().pitch, 0.0f, 0.1f * DEG);
}

TEST(AttitudeFilterSingular, UpsideDown)
{
  // 真逆さま（Roll 180°）で始めても値が有限で、起こすと水平に戻る
  AttitudeFilter filter(0.5f);
  filter.Update(ZERO, Up(179.0f * DEG, 0.0f).v, DT);
  ASSERT_TRUE(filter.IsInitialized());
  EXPECT_NEAR(std::fabs(filter.Get().roll), 179.0f * DEG, 0.1f * DEG);
  Advance(filter, ZERO, Up(0.0f, 0.0f), DT, 20.0f);
  EXPECT_TRUE(IsFinite(filter.Get()));
  EXPECT_NEAR(filter.Get().roll, 0.0f, 0.1f * DEG);
  EXPECT_NEAR(filter.Get().pitch, 0.0f, 0.1f * DEG);
}

TEST(AttitudeFilterGuard, NanAccelBeforeInit)
{
  AttitudeFilter filter(0.5f);
  const float nan_accel[3] = {std::nanf(""), 0.0f, 9.8f};
  filter.Update(ZERO, nan_accel, DT);
  EXPECT_FALSE(filter.IsInitialized());
  filter.Update(ZERO, Up(20.0f * DEG, 0.0f).v, DT);
  EXPECT_TRUE(filter.IsInitialized());
  EXPECT_NEAR(filter.Get().roll, 20.0f * DEG, 0.01f * DEG);
}

TEST(AttitudeFilterGuard, NanInputAfterInit)
{
  // 壊れた入力の回は捨てる。姿勢も角速度も、前の値のまま
  AttitudeFilter filter = Level(0.5f);
  const float gyro[3] = {0.0f, 0.0f, 1.0f};
  Advance(filter, gyro, Up(0.0f, 0.0f), DT, 0.1f);
  const float nan_gyro[3] = {std::nanf(""), 0.0f, 1.0f};
  const float nan_accel[3] = {0.0f, std::nanf(""), 9.8f};
  filter.Update(nan_gyro, Up(0.0f, 0.0f).v, DT);
  filter.Update(gyro, nan_accel, DT);
  EXPECT_TRUE(IsFinite(filter.Get()));
  EXPECT_NEAR(filter.Get().yaw, 0.1f, 1e-3f);
  float rate[3] = {};
  filter.GetRate(rate);
  EXPECT_FLOAT_EQ(rate[0], 0.0f);
  EXPECT_FLOAT_EQ(rate[2], 1.0f);
}

TEST(AttitudeFilterGuard, TimeConstantShorterThanDt)
{
  // 時定数が dt より短くても、行きすぎて振れない（1 回で、加速度の傾きに合わせるところまで）
  AttitudeFilter filter = Level(0.001f);
  for (int i = 0; i < 100; ++i) {
    filter.Update(ZERO, Up(30.0f * DEG, 0.0f).v, 0.01f);
    ASSERT_GT(filter.Get().roll, -0.1f * DEG) << "step " << i;
    ASSERT_LT(filter.Get().roll, 30.1f * DEG) << "step " << i;
  }
  EXPECT_NEAR(filter.Get().roll, 30.0f * DEG, 0.5f * DEG);
}

TEST(AttitudeFilterReset, KeepsSettings)
{
  const float gyro[3] = {0.05f, 0.0f, 0.0f};
  const float bias[3] = {0.02f, 0.0f, 0.0f};
  AttitudeFilter filter(0.5f);
  filter.SetGyroBias(bias);
  filter.Update(ZERO, Up(0.0f, 0.0f).v, DT);
  Advance(filter, gyro, Up(0.0f, 0.0f), DT, 5.0f);
  const float roll_before = filter.Get().roll;
  // 残ったバイアス 0.03 rad/s × 時定数 0.5 s
  EXPECT_NEAR(roll_before, std::asin(0.015f), 0.1f * DEG);

  filter.Reset();
  EXPECT_FALSE(filter.IsInitialized());
  EXPECT_FLOAT_EQ(filter.Get().roll, 0.0f);
  float rate[3] = {1.0f, 1.0f, 1.0f};
  filter.GetRate(rate);
  EXPECT_FLOAT_EQ(rate[0], 0.0f);

  filter.Update(ZERO, Up(0.0f, 0.0f).v, DT);
  EXPECT_TRUE(filter.IsInitialized());
  Advance(filter, gyro, Up(0.0f, 0.0f), DT, 5.0f);
  EXPECT_NEAR(filter.Get().roll, roll_before, 0.01f * DEG);
}

}  // namespace rabcl
