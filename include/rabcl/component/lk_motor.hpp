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
  // モータ OFF（0x80）。返事に角度は入っていないものとして、DecodeFeedback は false を返す。
  // 実機では未確認。止める条件を付ける前に、台上で止まることを確かめる
  bool EncodeDisable(CanMotorFrame & out) const override;
  void EncodeIdle(CanMotorFrame & out) const override;
  // 止めていなければ、フィードバックが一度も無い間と、途絶中だけ必要。
  // 止めたあとは読み出さないので、途絶のままになる
  bool NeedsWakeUp(const JointStatus & status) const override;

private:
  bool Supports(ControlMode mode) const override;
  bool EncodeMotor(const JointCommand & command, CanMotorFrame & out) const override;
  bool DecodeMotor(const uint8_t data[8], MotorState & state) const override;
};
}  // namespace rabcl

#endif  // RABCL__COMPONENT__LK_MOTOR_HPP_
