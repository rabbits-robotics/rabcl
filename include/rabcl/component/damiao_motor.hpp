#ifndef RABCL__COMPONENT__DAMIAO_MOTOR_HPP_
#define RABCL__COMPONENT__DAMIAO_MOTOR_HPP_

#include <cstdint>

#include "rabcl/component/motor_base.hpp"

namespace rabcl
{
// 型番で違うのは、値の範囲とギア比だけ
enum class DamiaoModel : uint8_t {DM2325, DM3507, DM4310};

// DAMIAO のモータ。動かし方は MIT と VELOCITY（モータ側の設定と合わせる）
class DamiaoMotor : public MotorBase
{
public:
  DamiaoMotor(const MotorConfig & config, DamiaoModel model);

  void EncodeWakeUp(MotorFrame & out) const override;
  bool EncodeDisable(MotorFrame & out) const override;
  // ゲイン 0 の MIT を送る。MIT で動かすモータ用
  void EncodeIdle(MotorFrame & out) const override;
  // 止めていなければ、いつも必要（電源が入り直しても、また動けるように）
  bool NeedsWakeUp(const JointStatus & status) const override;

private:
  bool Supports(ControlMode mode) const override;
  bool EncodeMotor(const JointCommand & command, MotorFrame & out) const override;
  bool DecodeMotor(const uint8_t data[8], MotorState & state) const override;

  DamiaoModel model_;
};
}  // namespace rabcl

#endif  // RABCL__COMPONENT__DAMIAO_MOTOR_HPP_
