#ifndef RABCL__COMPONENT__LK_MOTOR_HPP_
#define RABCL__COMPONENT__LK_MOTOR_HPP_

#include <cstdint>

#include "rabcl/component/can_motor_base.hpp"

namespace rabcl
{
// LK（瓴控）のモータ。動かし方は TORQUE だけ。聞かれたときだけフィードバックを返す
class LkMotor : public CanMotorBase
{
public:
  explicit LkMotor(const CanMotorConfig & config);

  void EncodeWakeUp(CanMotorFrame & out) const override;
  // 使っていないので、いつも false
  bool EncodeDisable(CanMotorFrame & out) const override;
  void EncodeIdle(CanMotorFrame & out) const override;
  // フィードバックが一度も無い間と、途絶中だけ必要
  bool NeedsWakeUp(const JointStatus & status) const override;

private:
  bool Supports(ControlMode mode) const override;
  bool EncodeMotor(const JointCommand & command, CanMotorFrame & out) const override;
  bool DecodeMotor(const uint8_t data[8], MotorState & state) const override;
};
}  // namespace rabcl

#endif  // RABCL__COMPONENT__LK_MOTOR_HPP_
