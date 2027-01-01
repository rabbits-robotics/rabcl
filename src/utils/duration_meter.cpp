#include "rabcl/utils/duration_meter.hpp"

#include <algorithm>

namespace rabcl
{
void DurationMeter::Add(int64_t start_us, int64_t end_us)
{
  if (end_us < start_us) {
    return;
  }
  const uint32_t duration_us = static_cast<uint32_t>(end_us - start_us);
  ++count_;
  sum_us_ += duration_us;
  max_us_ = std::max(max_us_, duration_us);
}

DurationStats DurationMeter::Take()
{
  DurationStats stats = {count_, 0, max_us_};
  if (count_ > 0) {
    stats.mean_us = static_cast<uint32_t>(sum_us_ / count_);
  }
  count_ = 0;
  sum_us_ = 0;
  max_us_ = 0;
  return stats;
}
}  // namespace rabcl
