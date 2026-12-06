#include "rabcl/controller/leg_damper.hpp"

namespace rabcl
{
LegDamper::LegDamper(const LegDamperConfig & config)
: config_(config)
{
}

void LegDamper::Reset(float angle)
{
  ramped_ = angle;
  vel_filtered_ = 0.0f;
}

MitCommand LegDamper::Update(float target, float angle, float vel, float dt, float load_torque)
{
  (void)angle;  // バネはモータ側の kp に任せる。目標との差は tff に使わない
  if (dt > 0.0f) {
    const float step = config_.ramp_rate * dt;
    const float diff = target - ramped_;
    if (diff > step) {
      ramped_ += step;
    } else if (diff < -step) {
      ramped_ -= step;
    } else {
      ramped_ = target;
    }
  }
  if (config_.velocity_tau > 0.0f && dt > 0.0f) {
    vel_filtered_ += (vel - vel_filtered_) * dt / (config_.velocity_tau + dt);
  } else {
    vel_filtered_ = vel;
  }
  // 不感帯つきの飽和。−1 〜 +1、符号は速度と同じ
  const float speed = vel_filtered_ < 0.0f ? -vel_filtered_ : vel_filtered_;
  float ratio = 0.0f;
  if (speed > config_.friction_dead) {
    if (config_.friction_full > config_.friction_dead) {
      ratio = (speed - config_.friction_dead) / (config_.friction_full - config_.friction_dead);
      ratio = ratio > 1.0f ? 1.0f : ratio;
    } else {
      ratio = 1.0f;
    }
    if (vel_filtered_ < 0.0f) {
      ratio = -ratio;
    }
  }
  const float tff = load_torque + config_.friction_ff * ratio;
  return {ramped_, 0.0f, config_.kp, config_.kd, tff};
}
}  // namespace rabcl
