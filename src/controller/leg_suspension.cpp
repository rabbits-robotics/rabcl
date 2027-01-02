#include "rabcl/controller/leg_suspension.hpp"

#include <algorithm>
#include <cmath>

namespace rabcl
{
LegSuspension::LegSuspension(const LegSuspensionConfig & config)
: config_(config), posture_(config.posture),
  legs_{Leg(config.damper), Leg(config.damper), Leg(config.damper), Leg(config.damper)}
{
}

bool LegSuspension::IsValid() const
{
  for (const float azimuth : config_.posture.leg_azimuth) {
    if (!std::isfinite(azimuth)) {
      return false;
    }
  }
  // 可動域の両端で、リンクが組める寸法であること
  const float theta_max = config_.posture.linkage.theta_max;
  LegPose pose;
  if (!(theta_max > 0.0f) || !posture_.GetLinkage().Forward(0.0f, pose) ||
    !posture_.GetLinkage().Forward(theta_max, pose))
  {
    return false;
  }
  const LegDamperConfig & damper = config_.damper;
  return config_.posture.drop_min < config_.posture.drop_max &&
         config_.posture.tilt_radius >= 0.0f && damper.kp >= 0.0f && damper.kd >= 0.0f &&
         damper.friction_ff >= 0.0f && damper.velocity_tau >= 0.0f && damper.ramp_rate > 0.0f &&
         config_.load_force >= 0.0f && config_.dt_max_s > 0.0f;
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
