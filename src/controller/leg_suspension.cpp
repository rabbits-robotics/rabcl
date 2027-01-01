#include "rabcl/controller/leg_suspension.hpp"

#include <algorithm>

namespace rabcl
{
LegSuspension::LegSuspension(const LegSuspensionConfig & config)
: config_(config), posture_(config.posture),
  legs_{Leg(config.damper), Leg(config.damper), Leg(config.damper), Leg(config.damper)}
{
}

JointOutput LegSuspension::Update(
  int leg, const PoseCommand & pose, float neck_yaw, const JointStatus & status, int64_t now_us)
{
  JointOutput output;
  if (leg < 0 || leg >= LEG_COUNT) {
    return output;  // SKIP
  }
  if (status.tripped) {
    output.action = JointAction::DISABLE;
    return output;
  }
  if (!status.state.enabled || status.rx_count == 0 || status.stale) {
    return output;  // SKIP
  }
  Leg & l = legs_[leg];
  if (status.enable_edge || !l.started) {
    l.damper.Reset(status.state.position);
    l.last_us = now_us;
    l.started = true;
    output.used_enable_edge = status.enable_edge;
  }
  float target = l.damper.GetRampedTarget();
  if (pose.present) {
    float targets[LEG_COUNT];
    posture_.Solve(pose.height, pose.roll, pose.pitch, neck_yaw, targets);
    target = targets[leg];
  }
  const float dt =
    std::clamp(static_cast<float>(now_us - l.last_us) / 1e6f, 0.0f, config_.dt_max_s);
  l.last_us = now_us;
  // 荷重を支える分 = 荷重 [N] × 車輪の下がりのヤコビアン [m/rad]（姿勢で変わる）
  const float load_torque =
    config_.load_force * posture_.GetLinkage().DropJacobian(status.state.position);
  const MitCommand mit =
    l.damper.Update(target, status.state.position, status.state.velocity, dt, load_torque);
  output.action = JointAction::COMMAND;
  output.command.position = mit.pos;
  output.command.velocity = mit.vel;
  output.command.torque = mit.tff;
  output.command.kp = mit.kp;
  output.command.kd = mit.kd;
  output.target = mit.pos;
  return output;
}
}  // namespace rabcl
