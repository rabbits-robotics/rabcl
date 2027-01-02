#include "rabcl/monitor/joint_monitor.hpp"

#include <cmath>

namespace rabcl
{
JointMonitor::JointMonitor(const JointMonitorConfig & config)
: config_(config)
{
}

bool JointMonitor::IsValid() const
{
  return config_.timeout_us > 0 &&
         !std::isnan(config_.trip_effort) && !std::isnan(config_.trip_temperature);
}

void JointMonitor::OnFeedback(const MotorState & state, int64_t now_us)
{
  const bool first_or_resumed = status_.rx_count == 0 || status_.stale;
  const bool was_enabled = status_.state.enabled;
  status_.state = state;
  ++status_.rx_count;
  if (first_or_resumed) {
    status_.fresh_count = 1;
  } else if (status_.fresh_count < UINT32_MAX) {
    ++status_.fresh_count;
  }
  status_.stale = false;
  last_feedback_us_ = now_us;
  if (state.enabled && !was_enabled) {
    status_.enable_edge = true;
  }
  if (ShouldTrip(state)) {
    status_.tripped = true;
  }
}

void JointMonitor::CheckTimeout(int64_t now_us)
{
  if (status_.rx_count == 0) {
    return;
  }
  if (now_us - last_feedback_us_ > config_.timeout_us) {
    status_.stale = true;
    status_.state.enabled = false;
  }
}

void JointMonitor::ClearEnableEdge()
{
  status_.enable_edge = false;
}

const JointStatus & JointMonitor::GetStatus() const
{
  return status_;
}

bool JointMonitor::ShouldTrip(const MotorState & state) const
{
  if (config_.trip_on_fault && state.fault) {
    return true;
  }
  if (!state.enabled) {
    return false;
  }
  const bool over_effort =
    config_.trip_effort > 0.0f && std::fabs(state.effort) > config_.trip_effort;
  const bool over_temperature =
    config_.trip_temperature > 0.0f && state.temperature > config_.trip_temperature;
  return over_effort || over_temperature;
}
}  // namespace rabcl
