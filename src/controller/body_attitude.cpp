#include "rabcl/controller/body_attitude.hpp"

#include <cmath>

#include "rabcl/utils/utils.hpp"

namespace rabcl
{

void BodyAttitude::UpdateFromImu(const Attitude & imu, const NeckAngles & joint_at_imu_time)
{
  if (yaw_tracking_) {
    if (anchor_pending_) {
      AnchorImu(imu, joint_at_imu_time);
      anchor_pending_ = false;
    }
    body_.yaw = Utils::WrapPi(imu.yaw + imu_yaw_offset_ - joint_at_imu_time.yaw);
  }
  body_.pitch = imu.pitch - joint_at_imu_time.pitch;
  body_.roll = imu.roll - joint_at_imu_time.roll;
}

Attitude BodyAttitude::Lead(const Attitude & imu, const float gyro[3], float lead)
{
  // yaw が決まらなくなる手前（pitch が ±84° より先）では進めない
  static constexpr float COS_PITCH_MIN = 0.1f;
  const float cos_pitch = std::cos(imu.pitch);
  if (!std::isfinite(lead) || lead <= 0.0f || !std::isfinite(gyro[1]) || !std::isfinite(gyro[2]) ||
    !std::isfinite(cos_pitch) || std::fabs(cos_pitch) < COS_PITCH_MIN)
  {
    return imu;
  }
  // センサの角速度 → yaw / pitch の変化の速さ（ZYX のオイラー角）
  const float sin_roll = std::sin(imu.roll);
  const float cos_roll = std::cos(imu.roll);
  const float yaw_rate = (sin_roll * gyro[1] + cos_roll * gyro[2]) / cos_pitch;
  const float pitch_rate = cos_roll * gyro[1] - sin_roll * gyro[2];
  if (!std::isfinite(yaw_rate) || !std::isfinite(pitch_rate)) {
    return imu;
  }
  Attitude led = imu;
  led.yaw = Utils::WrapPi(imu.yaw + yaw_rate * lead);
  led.pitch = imu.pitch + pitch_rate * lead;
  return led;
}

void BodyAttitude::AnchorImu(const Attitude & imu, const NeckAngles & joint_at_imu_time)
{
  imu_yaw_offset_ = Utils::WrapPi(body_.yaw - (imu.yaw - joint_at_imu_time.yaw));
}

void BodyAttitude::UpdateFromChassisRate(float wz, float dt)
{
  if (yaw_tracking_) {
    body_.yaw = Utils::WrapPi(body_.yaw + wz * dt);
  }
}

void BodyAttitude::SetYawTracking(bool enabled)
{
  if (enabled && !yaw_tracking_) {
    anchor_pending_ = true;
  }
  yaw_tracking_ = enabled;
}

bool BodyAttitude::IsTrackingYaw() const
{
  return yaw_tracking_;
}

Attitude BodyAttitude::Get() const
{
  return body_;
}

void BodyAttitude::Reset()
{
  body_ = {0.0f, 0.0f, 0.0f};
  imu_yaw_offset_ = 0.0f;
  anchor_pending_ = false;
}

}  // namespace rabcl
