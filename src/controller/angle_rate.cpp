#include "rabcl/controller/angle_rate.hpp"

#include <algorithm>
#include <cmath>

#include "rabcl/utils/utils.hpp"

namespace rabcl
{
AngleRate::AngleRate(const AngleRateConfig & config)
: config_(config)
{
}

float AngleRate::Update(float angle, float dt)
{
  if (!std::isfinite(angle)) {
    return rate_;
  }
  if (!has_prev_ || !std::isfinite(dt) || dt <= 0.0f) {
    prev_ = angle;
    has_prev_ = true;
    return rate_;
  }
  const float raw = Utils::WrapPi(angle - prev_) / dt;
  prev_ = angle;
  const float alpha = config_.tau > 0.0f ? dt / (config_.tau + dt) : 1.0f;
  rate_ += (raw - rate_) * alpha;
  if (config_.rate_max > 0.0f) {
    rate_ = std::clamp(rate_, -config_.rate_max, config_.rate_max);
  }
  return rate_;
}

void AngleRate::Reset()
{
  rate_ = 0.0f;
  has_prev_ = false;
}
}  // namespace rabcl
