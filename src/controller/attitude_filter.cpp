#include "rabcl/controller/attitude_filter.hpp"

#include <cmath>

namespace rabcl
{

namespace
{

constexpr float STANDARD_GRAVITY = 9.80665f;                    // [m/s^2]
constexpr float INIT_ACCEL_MIN = 0.5f * STANDARD_GRAVITY;       // この範囲の加速度だけを、最初の傾きに使う
constexpr float INIT_ACCEL_MAX = 1.5f * STANDARD_GRAVITY;
constexpr float CORRECTION_ACCEL_MIN = 0.1f * STANDARD_GRAVITY;  // これ未満は、向きが決まらないので補正しない

}  // namespace

AttitudeFilter::AttitudeFilter(float time_constant_s)
: time_constant_s_(time_constant_s)
{
}

void AttitudeFilter::Update(const float gyro[3], const float accel[3], float dt)
{
  // 壊れた入力（NaN、無限大）の回は捨てる。姿勢も角速度も、前の値のまま
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(gyro[i]) || !std::isfinite(accel[i])) {
      return;
    }
  }
  if (!std::isfinite(dt)) {
    return;
  }

  const float accel_norm = std::sqrt(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] *
      accel[2]);

  if (!initialized_) {
    for (int i = 0; i < 3; ++i) {
      rate_[i] = gyro[i] - bias_[i];
    }
    if (accel_norm < INIT_ACCEL_MIN || accel_norm > INIT_ACCEL_MAX) {
      return;
    }
    const float roll = std::atan2(accel[1], accel[2]);
    const float pitch = std::atan2(-accel[0], std::sqrt(accel[1] * accel[1] + accel[2] * accel[2]));
    const float cr = std::cos(0.5f * roll);
    const float sr = std::sin(0.5f * roll);
    const float cp = std::cos(0.5f * pitch);
    const float sp = std::sin(0.5f * pitch);
    q_[0] = cr * cp;
    q_[1] = sr * cp;
    q_[2] = cr * sp;
    q_[3] = -sr * sp;
    initialized_ = true;
    return;
  }

  if (dt <= 0.0f) {
    return;
  }

  float w[3] = {};
  for (int i = 0; i < 3; ++i) {
    rate_[i] = gyro[i] - bias_[i];
    w[i] = rate_[i];
  }

  if (time_constant_s_ > 0.0f && accel_norm >= CORRECTION_ACCEL_MIN) {
    const float up[3] = {
      2.0f * (q_[1] * q_[3] - q_[0] * q_[2]),
      2.0f * (q_[0] * q_[1] + q_[2] * q_[3]),
      q_[0] * q_[0] - q_[1] * q_[1] - q_[2] * q_[2] + q_[3] * q_[3]};
    const float a[3] = {accel[0] / accel_norm, accel[1] / accel_norm, accel[2] / accel_norm};
    // 時定数が dt より短いときは、1 回で加速度の傾きに合わせるところまでにする（行きすぎて振れないように）
    const float gain = time_constant_s_ > dt ? 1.0f / time_constant_s_ : 1.0f / dt;
    w[0] += (a[1] * up[2] - a[2] * up[1]) * gain;
    w[1] += (a[2] * up[0] - a[0] * up[2]) * gain;
    w[2] += (a[0] * up[1] - a[1] * up[0]) * gain;
  }

  const float half_dt = 0.5f * dt;
  const float q0 = q_[0] + (-q_[1] * w[0] - q_[2] * w[1] - q_[3] * w[2]) * half_dt;
  const float q1 = q_[1] + (q_[0] * w[0] + q_[2] * w[2] - q_[3] * w[1]) * half_dt;
  const float q2 = q_[2] + (q_[0] * w[1] - q_[1] * w[2] + q_[3] * w[0]) * half_dt;
  const float q3 = q_[3] + (q_[0] * w[2] + q_[1] * w[1] - q_[2] * w[0]) * half_dt;
  const float norm = std::sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  if (!(norm > 0.0f) || !std::isfinite(norm)) {
    return;  // 入力が壊れている（NaN など）。前の姿勢を保つ
  }
  q_[0] = q0 / norm;
  q_[1] = q1 / norm;
  q_[2] = q2 / norm;
  q_[3] = q3 / norm;
}

void AttitudeFilter::SetTimeConstant(float time_constant_s)
{
  time_constant_s_ = time_constant_s;
}

void AttitudeFilter::SetGyroBias(const float bias[3])
{
  for (int i = 0; i < 3; ++i) {
    bias_[i] = bias[i];
  }
}

Attitude AttitudeFilter::Get() const
{
  Attitude attitude = {0.0f, 0.0f, 0.0f};
  if (!initialized_) {
    return attitude;
  }
  // Z-Y-X の順の角度。Pitch は、数値の誤差で asin の引数が ±1 を超えないように切る
  float sin_pitch = 2.0f * (q_[0] * q_[2] - q_[3] * q_[1]);
  if (sin_pitch > 1.0f) {
    sin_pitch = 1.0f;
  } else if (sin_pitch < -1.0f) {
    sin_pitch = -1.0f;
  }
  attitude.roll = std::atan2(2.0f * (q_[0] * q_[1] + q_[2] * q_[3]),
      1.0f - 2.0f * (q_[1] * q_[1] + q_[2] * q_[2]));
  attitude.pitch = std::asin(sin_pitch);
  attitude.yaw = std::atan2(2.0f * (q_[0] * q_[3] + q_[1] * q_[2]),
      1.0f - 2.0f * (q_[2] * q_[2] + q_[3] * q_[3]));
  return attitude;
}

void AttitudeFilter::GetRate(float rate[3]) const
{
  for (int i = 0; i < 3; ++i) {
    rate[i] = rate_[i];
  }
}

void AttitudeFilter::Reset()
{
  q_[0] = 1.0f;
  q_[1] = 0.0f;
  q_[2] = 0.0f;
  q_[3] = 0.0f;
  for (int i = 0; i < 3; ++i) {
    rate_[i] = 0.0f;
  }
  initialized_ = false;
}

}  // namespace rabcl
