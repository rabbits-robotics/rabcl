#include "rabcl/controller/wheel_ramp.hpp"

#include <cmath>

namespace rabcl
{
WheelRamp::WheelRamp(const WheelRampConfig & config)
: config_(config)
{
}

void WheelRamp::SetMode(bool spin, bool powered)
{
  spin_ = spin;
  powered_ = powered;
  if (spin) {
    settling_ = true;
  }
  if (!powered) {
    for (float & w : wheel_) {
      w = 0.0f;
    }
    settling_ = false;
  }
  if (config_.accel <= 0.0f) {
    settling_ = false;  // なだらかにしないなら、車輪はすぐ目標に着く
  }
}

void WheelRamp::Update(const float target[WHEEL_COUNT], float dt)
{
  if (!powered_) {
    return;
  }
  float goal[WHEEL_COUNT];
  float diff_max = 0.0f;
  float goal_mean = 0.0f;
  for (int i = 0; i < WHEEL_COUNT; ++i) {
    goal[i] = std::isfinite(target[i]) ? target[i] : 0.0f;
    diff_max = std::fmax(diff_max, std::fabs(goal[i] - wheel_[i]));
    goal_mean += goal[i] / WHEEL_COUNT;
  }
  const float step_dt = (std::isfinite(dt) && dt > 0.0f) ? dt : 0.0f;
  const float max_step = config_.accel * step_dt;
  if (config_.accel <= 0.0f || diff_max <= max_step) {
    for (int i = 0; i < WHEEL_COUNT; ++i) {
      wheel_[i] = goal[i];
    }
  } else {
    const float scale = max_step / diff_max;
    for (int i = 0; i < WHEEL_COUNT; ++i) {
      wheel_[i] += (goal[i] - wheel_[i]) * scale;
    }
  }
  if (!spin_ && std::fabs(Mean() - goal_mean) <= SETTLE_TOLERANCE) {
    settling_ = false;
  }
}

float WheelRamp::GetWheel(int index) const
{
  return (index >= 0 && index < WHEEL_COUNT) ? wheel_[index] : 0.0f;
}

float WheelRamp::GetWz() const
{
  return config_.rot_to_body * Mean();
}

float WheelRamp::GetYawRateTarget() const
{
  return IsTrackingYaw() ? -GetWz() : 0.0f;
}

void WheelRamp::Reset()
{
  for (float & w : wheel_) {
    w = 0.0f;
  }
  spin_ = false;
  settling_ = false;
  powered_ = false;
}

float WheelRamp::Mean() const
{
  float sum = 0.0f;
  for (float w : wheel_) {
    sum += w;
  }
  return sum / WHEEL_COUNT;
}
}  // namespace rabcl
