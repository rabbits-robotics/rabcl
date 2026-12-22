#include "rabcl/controller/motion_sequence.hpp"

#include <cmath>
#include <limits>

namespace rabcl
{
namespace
{
// 数えるだけの値は、int の上限で止める（あふれさせない）
int AddSaturated(int value, double add)
{
  const double max = static_cast<double>(std::numeric_limits<int>::max());
  const double sum = static_cast<double>(value) + add;
  return sum >= max ? std::numeric_limits<int>::max() : static_cast<int>(sum);
}
}  // namespace

MotionSequence::MotionSequence(const std::vector<MotionStep> & steps, int channel_count, int repeat)
: steps_(steps), channel_count_(channel_count > 0 ? channel_count : 0), repeat_(repeat),
  completed_(channel_count_, 0.0), cycle_net_(channel_count_, 0.0)
{
  Start();
}

bool MotionSequence::Valid(const MotionStep & step, int channel_count)
{
  if (step.channel < 0 || step.channel >= channel_count) {
    return false;
  }
  if (!std::isfinite(step.delta) || !std::isfinite(step.rate) || !std::isfinite(step.hold)) {
    return false;
  }
  if (step.hold < 0.0f || (step.delta != 0.0f && step.rate <= 0.0f)) {
    return false;
  }
  return MoveTime(step) + static_cast<double>(step.hold) >= MIN_STEP_TIME;
}

double MotionSequence::MoveTime(const MotionStep & step)
{
  return step.delta == 0.0f ?
         0.0 : std::fabs(static_cast<double>(step.delta)) / static_cast<double>(step.rate);
}

void MotionSequence::Start()
{
  completed_.assign(channel_count_, 0.0);
  index_ = 0;
  cycle_ = 0;
  started_ = 0;
  time_ = 0.0;
  finished_ = true;
  cycle_net_.assign(channel_count_, 0.0);
  cycle_time_ = 0.0;
  cycle_steps_ = 0;
  for (size_t i = 0; i < steps_.size(); ++i) {
    const MotionStep & step = steps_[i];
    if (!Valid(step, channel_count_)) {
      continue;
    }
    if (finished_) {
      index_ = static_cast<int>(i);
      started_ = 1;
      finished_ = false;
    }
    cycle_net_[step.channel] += static_cast<double>(step.delta);
    cycle_time_ += MoveTime(step) + static_cast<double>(step.hold);
    ++cycle_steps_;
  }
}

void MotionSequence::Reset()
{
  Start();
}

// 次の使える段へ進む。使える段が 1 つはあるときだけ呼ぶ（いまの段がそう）
void MotionSequence::Advance()
{
  const int last = index_;
  const int n = static_cast<int>(steps_.size());
  do {
    ++index_;
    if (index_ >= n) {
      index_ = 0;
      cycle_ = AddSaturated(cycle_, 1.0);
      if (repeat_ > 0 && cycle_ >= repeat_) {
        index_ = last;
        finished_ = true;
        return;
      }
    }
  } while (!Valid(steps_[index_], channel_count_));
  started_ = AddSaturated(started_, 1.0);
}

// 並び 1 周より長く進んでいたら、周の単位でまとめて進める。何周進めても、いまの段と、段の中の時刻は変わらない。
// 回数が決まっているときは、最後の 1 周を残す（終わりは、段を 1 つずつ進めるほうで決める）
void MotionSequence::SkipCycles()
{
  if (finished_ || time_ < cycle_time_) {
    return;
  }
  double cycles = std::floor(time_ / cycle_time_);
  if (repeat_ > 0) {
    const double left = static_cast<double>(repeat_ - 1 - cycle_);
    if (left <= 0.0) {
      return;
    }
    if (cycles > left) {
      cycles = left;
      time_ -= cycles * cycle_time_;
    } else {
      time_ = std::fmod(time_, cycle_time_);
    }
  } else {
    time_ = std::fmod(time_, cycle_time_);
  }
  for (int ch = 0; ch < channel_count_; ++ch) {
    completed_[ch] += cycles * cycle_net_[ch];
  }
  cycle_ = AddSaturated(cycle_, cycles);
  started_ = AddSaturated(started_, cycles * static_cast<double>(cycle_steps_));
}

void MotionSequence::Update(float dt)
{
  if (finished_ || !std::isfinite(dt) || dt <= 0.0f) {
    return;
  }
  time_ += static_cast<double>(dt);
  SkipCycles();
  while (!finished_) {
    const MotionStep & step = steps_[index_];
    const double duration = MoveTime(step) + static_cast<double>(step.hold);
    if (time_ < duration) {
      break;
    }
    time_ -= duration;
    completed_[step.channel] += static_cast<double>(step.delta);
    Advance();
  }
  if (finished_) {
    time_ = 0.0;
  }
}

bool MotionSequence::moving() const
{
  return !finished_ && time_ < MoveTime(steps_[index_]);
}

double MotionSequence::offset(int channel) const
{
  if (channel < 0 || channel >= channel_count_) {
    return 0.0;
  }
  double value = completed_[channel];
  if (!finished_ && steps_[index_].channel == channel) {
    const MotionStep & step = steps_[index_];
    const double sign = step.delta < 0.0f ? -1.0 : 1.0;
    value += moving() ?
      sign * static_cast<double>(step.rate) * time_ : static_cast<double>(step.delta);
  }
  return value;
}

float MotionSequence::velocity(int channel) const
{
  if (channel < 0 || channel >= channel_count_ || !moving() || steps_[index_].channel != channel) {
    return 0.0f;
  }
  const MotionStep & step = steps_[index_];
  return step.delta < 0.0f ? -step.rate : step.rate;
}
}  // namespace rabcl
