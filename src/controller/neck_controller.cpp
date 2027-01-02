#include "rabcl/controller/neck_controller.hpp"

#include <algorithm>
#include <cmath>

#include "rabcl/utils/utils.hpp"

namespace rabcl
{
NeckController::NeckController(const NeckConfig & config)
: config_(config), yaw_pid_(config.yaw_pid)
{
}

bool NeckController::IsValid() const
{
  return config_.yaw_pid.output_max > 0.0f && config_.yaw_pid.integral_max >= 0.0f &&
         config_.yaw_ramp_rate > 0.0f && config_.pitch_min < config_.pitch_max &&
         std::isfinite(config_.pitch_gravity_ff) && config_.dt_max_s > 0.0f;
}

JointOutput NeckController::UpdateYaw(
  const YawTarget & target, const BodyMotion & body, const JointStatus & yaw, int64_t now_us)
{
  JointOutput output;
  if (yaw.tripped) {
    output.action = JointAction::DISABLE;
    return output;
  }
  if (yaw.rx_count == 0 || yaw.stale) {
    yaw_restart_ = true;
    return output;  // SKIP
  }
  const bool settling = yaw.fresh_count < config_.yaw_settle_count;
  if (settling || yaw_restart_ || !target.present) {
    // 次の指示は今の角度から始める。積もった積分も、ここで捨てる
    yaw_ramp_ = yaw.state.position;
    yaw_last_us_ = now_us;
    yaw_pid_.Reset();
  }
  yaw_restart_ = settling;
  if (settling || !target.present) {
    output.action = JointAction::IDLE;
    return output;
  }
  // ゲインが変わったら差し替える（積もった積分は残る）
  if (target.kp != yaw_pid_.GetConfig().kp || target.kd != yaw_pid_.GetConfig().kd) {
    AnglePidConfig pid = yaw_pid_.GetConfig();
    pid.kp = target.kp;
    pid.kd = target.kd;
    yaw_pid_.SetConfig(pid);
  }
  const float goal = gimbal_.Solve({target.angle, 0.0f, 0.0f}, body.attitude).yaw;
  const float dt =
    std::clamp(static_cast<float>(now_us - yaw_last_us_) / 1e6f, 0.0f, config_.dt_max_s);
  yaw_last_us_ = now_us;
  const float step = config_.yaw_ramp_rate * dt;
  const float diff = std::clamp(Utils::WrapPi(goal - yaw_ramp_), -step, step);
  yaw_ramp_ = Utils::WrapPi(yaw_ramp_ + diff);
  // 首の目標は、胴体の回転と逆向きに動く。その速さを D 項の速度の目標にして、引き戻す力を出さない
  const float rate = -body.yaw_rate + target.rate;
  output.action = JointAction::COMMAND;
  output.target = yaw_ramp_;
  output.command.torque =
    yaw_pid_.Calc(yaw_ramp_, rate, yaw.state.position, yaw.state.velocity, dt);
  return output;
}

JointOutput NeckController::UpdatePitch(
  const PitchTarget & target, const Attitude & body, const JointStatus & pitch) const
{
  JointOutput output;
  if (pitch.tripped) {
    output.action = JointAction::DISABLE;
    return output;
  }
  if (!pitch.state.enabled || pitch.rx_count == 0 || pitch.stale) {
    return output;  // SKIP
  }
  if (!target.present) {
    output.action = JointAction::IDLE;
    return output;
  }
  output.action = JointAction::COMMAND;
  output.command.position = std::clamp(
    gimbal_.Solve({0.0f, target.angle, 0.0f}, body).pitch, config_.pitch_min, config_.pitch_max);
  output.command.kp = target.kp;
  output.command.kd = target.kd;
  output.command.torque = config_.pitch_gravity_ff * std::sin(pitch.state.position);
  output.target = output.command.position;
  return output;
}
}  // namespace rabcl
