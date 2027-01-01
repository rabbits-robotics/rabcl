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

JointAnswer NeckController::AnswerYaw(
  const YawTarget & target, const BodyMotion & body, const JointStatus & yaw, int64_t now_us)
{
  JointAnswer answer;
  if (yaw.rx_count == 0 || yaw.stale) {
    yaw_restart_ = true;
    return answer;  // SKIP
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
    answer.action = JointAction::IDLE;
    return answer;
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
  answer.action = JointAction::COMMAND;
  answer.target = yaw_ramp_;
  answer.command.torque =
    yaw_pid_.Calc(yaw_ramp_, rate, yaw.state.position, yaw.state.velocity, dt);
  return answer;
}

JointAnswer NeckController::AnswerPitch(
  const PitchTarget & target, const Attitude & body, const JointStatus & pitch) const
{
  JointAnswer answer;
  if (!pitch.state.enabled || pitch.rx_count == 0 || pitch.stale) {
    return answer;  // SKIP
  }
  if (!target.present) {
    answer.action = JointAction::IDLE;
    return answer;
  }
  answer.action = JointAction::COMMAND;
  answer.command.position = std::clamp(
    gimbal_.Solve({0.0f, target.angle, 0.0f}, body).pitch, config_.pitch_min, config_.pitch_max);
  answer.command.kp = target.kp;
  answer.command.kd = target.kd;
  answer.command.torque = config_.pitch_gravity_ff * std::sin(pitch.state.position);
  answer.target = answer.command.position;
  return answer;
}
}  // namespace rabcl
