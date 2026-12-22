#include "rabcl/controller/angle_pid.hpp"

#include <algorithm>
#include <cmath>

#include "rabcl/utils/utils.hpp"

namespace rabcl
{
AnglePid::AnglePid(const AnglePidConfig & config)
: config_(config)
{
}

float AnglePid::Calc(
  float pos_target, float vel_target, float pos_actual, float vel_actual, float dt)
{
  const float err = Utils::WrapPi(pos_target - pos_actual);
  const float pd = config_.kp * err - config_.kd * (vel_actual - vel_target);
  const float err_abs = std::fabs(err);
  // 張り付きは、積分を進める前の出力で見る
  const bool saturated = std::fabs(pd + integral_) >= config_.output_max;
  const bool moving = std::fabs(vel_actual - vel_target) > config_.integral_vel_max;
  if (dt > 0.0f && err_abs >= config_.integral_deadband && err_abs <= config_.integral_zone &&
    !moving && !saturated)
  {
    integral_ = std::clamp(
      integral_ + config_.ki * err * dt, -config_.integral_max, config_.integral_max);
  }
  return std::clamp(pd + integral_, -config_.output_max, config_.output_max);
}

void AnglePid::Reset()
{
  integral_ = 0.0f;
}

void AnglePid::SetConfig(const AnglePidConfig & config)
{
  config_ = config;
  integral_ = std::clamp(integral_, -config_.integral_max, config_.integral_max);
}
}  // namespace rabcl
