#include "rabcl/controller/omni_chassis.hpp"

#include <algorithm>
#include <cmath>

#include "rabcl/utils/utils.hpp"

namespace rabcl
{
OmniChassis::OmniChassis(const OmniChassisConfig & config)
: config_(config), drive_(config.wheel_d, config.body_d),
  ramp_(WheelRampConfig{
    config.wheel_accel_max,
    config.rot_sign * static_cast<float>(config.wheel_d / config.body_d)})
{
}

bool OmniChassis::IsValid() const
{
  return config_.wheel_d > 0.0 && config_.body_d > 0.0 &&
         (config_.rot_sign == 1.0f || config_.rot_sign == -1.0f) &&
         config_.chassis_vel_max > 0.0f && config_.chassis_rot_max >= 0.0f &&
         std::isfinite(config_.spin_speed) && config_.wheel_vel_max > 0.0f &&
         !std::isnan(config_.wheel_accel_max) && config_.dt_max_s > 0.0f;
}

WheelSpeeds OmniChassis::Distribute(const ChassisCommand & command, float neck_yaw) const
{
  // 並進は、合成の大きさで切る（向きは保つ。斜めでも上限は同じ）
  double vx = command.vx;
  double vy = command.vy;
  Utils::LimitNorm(vx, vy, config_.chassis_vel_max);
  float wz = std::clamp(command.wz, -config_.chassis_rot_max, config_.chassis_rot_max);
  if (command.spin) {
    wz += config_.spin_speed;
  }
  double wheel[WheelRamp::WHEEL_COUNT];
  drive_.CalcVel(
    vx, vy, config_.rot_sign * wz, wheel[0], wheel[1], wheel[2], wheel[3], neck_yaw);

  // 旋回分は 4 輪で共通（OmniDrive の式）。上限を超えるときは並進分だけを縮めて、旋回を保つ
  const double wheel_max = config_.wheel_vel_max;
  const double rot_raw =
    static_cast<double>(config_.rot_sign * wz) * config_.body_d / config_.wheel_d;
  const double rot = std::clamp(rot_raw, -wheel_max, wheel_max);
  double trans_max = 0.0;
  for (double & w : wheel) {
    w -= rot_raw;
    trans_max = std::max(trans_max, std::fabs(w));
  }
  const double budget = wheel_max - std::fabs(rot);
  const double scale = (trans_max > budget && trans_max > 0.0) ? budget / trans_max : 1.0;
  WheelSpeeds speeds;
  for (int i = 0; i < WheelRamp::WHEEL_COUNT; ++i) {
    speeds.value[i] = static_cast<float>(rot + scale * wheel[i]);
  }
  return speeds;
}

void OmniChassis::SetMode(bool spin, bool powered)
{
  ramp_.SetMode(spin, powered);
}

JointOutput OmniChassis::Update(
  int wheel, const WheelSpeeds & goal, const JointStatus & status, int64_t now_us)
{
  JointOutput output;
  if (wheel < 0 || wheel >= WheelRamp::WHEEL_COUNT) {
    return output;  // SKIP
  }
  if (status.tripped) {
    output.action = JointAction::DISABLE;
    return output;
  }
  if (status.rx_count == 0 || status.stale) {
    return output;  // SKIP
  }
  const float dt = started_ ?
    std::clamp(static_cast<float>(now_us - last_us_) / 1e6f, 0.0f, config_.dt_max_s) : 0.0f;
  last_us_ = now_us;
  started_ = true;
  ramp_.Update(goal.value, dt);
  output.action = JointAction::COMMAND;
  output.command.velocity = ramp_.GetWheel(wheel);
  output.target = output.command.velocity;
  return output;
}

bool OmniChassis::IsTrackingYaw() const
{
  return ramp_.IsTrackingYaw();
}

float OmniChassis::GetYawRate() const
{
  return ramp_.IsTrackingYaw() ? ramp_.GetWz() : 0.0f;
}
}  // namespace rabcl
