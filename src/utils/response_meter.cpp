#include "rabcl/utils/response_meter.hpp"

#include <cmath>

namespace rabcl
{
ResponseMeter::ResponseMeter(const ResponseMeterConfig & config)
: config_(config)
{
}

void ResponseMeter::Begin(float direction)
{
  direction_ = direction < 0.0f ? -1.0f : 1.0f;
  moving_.clear();
  holding_.clear();
}

void ResponseMeter::Add(double t, float target, float actual, bool moving)
{
  if (!std::isfinite(t) || !std::isfinite(actual)) {
    return;
  }
  (moving ? moving_ : holding_).push_back(Sample{t, target, actual});
}

ResponseResult ResponseMeter::Result() const
{
  ResponseResult result = {};

  // 動かしている間の遅れ: 後ろ半分の（目標 − 実際）の平均。目標が無い標本は除き、半分以上に目標があれば出す
  if (!moving_.empty()) {
    const double begin = moving_.front().t;
    const double end = moving_.back().t;
    if (end - begin >= static_cast<double>(config_.min_move_time)) {
      const double half = begin + (end - begin) / 2.0;
      double sum = 0.0;
      int count = 0;
      int total = 0;
      for (const Sample & s : moving_) {
        if (s.t < half) {
          continue;
        }
        ++total;
        if (!std::isfinite(s.target)) {
          continue;
        }
        sum += static_cast<double>(direction_) * (static_cast<double>(s.target) - s.actual);
        ++count;
      }
      if (count > 0 && 2 * count >= total) {
        result.lag_valid = true;
        result.lag = static_cast<float>(sum / count);
      }
    }
  }

  if (holding_.empty()) {
    return result;
  }
  const double stop = holding_.front().t;
  // 最後の値: 止めている間の、最後の final_window の平均。止める時間が短いときは、後ろ半分まで
  // （前半を、行き過ぎを探す区間に残す）
  const double hold_span = holding_.back().t - stop;
  const double window = std::fmin(static_cast<double>(config_.final_window), hold_span / 2.0);
  const double window_begin = holding_.back().t - window;

  double final_sum = 0.0;
  int final_count = 0;
  for (const Sample & s : holding_) {
    if (s.t >= window_begin) {
      final_sum += s.actual;
      ++final_count;
    }
  }
  const double final_value = final_sum / final_count;  // 最後の標本は必ず入るので、0 では割らない

  result.valid = true;
  result.final_value = static_cast<float>(final_value);
  result.residual =
    static_cast<float>(static_cast<double>(direction_) * (final_value - holding_.front().actual));
  result.settled = true;
  result.settle_time = 0.0f;

  bool has_peak = false;
  double peak = 0.0;
  int side = -1;  // 動く向きの手前（まだ届いていない側）から来る
  bool outside = false;  // 直前の標本が幅の外
  for (const Sample & s : holding_) {
    const double error = static_cast<double>(direction_) * (s.actual - final_value);
    // 行き過ぎは、最後の値を出した区間より前で探す（区間の中は、平均の周りの揺れを拾うだけ）
    if (s.t < window_begin && (!has_peak || error > peak)) {
      has_peak = true;
      peak = error;
      result.overshoot_time = static_cast<float>(s.t - stop);
    }
    const bool out = std::fabs(error) > static_cast<double>(config_.settle_band);
    if (out) {
      const int now_side = error > 0.0 ? 1 : -1;
      if (now_side != side) {
        ++result.swings;
        side = now_side;
      }
      if (s.t >= window_begin) {
        result.settled = false;
      }
    } else if (outside) {
      result.settle_time = static_cast<float>(s.t - stop);
    }
    outside = out;
  }
  if (outside) {
    result.settled = false;
  }
  if (has_peak) {
    result.overshoot = static_cast<float>(peak);
  } else {
    result.overshoot_time = 0.0f;
  }
  return result;
}
}  // namespace rabcl
