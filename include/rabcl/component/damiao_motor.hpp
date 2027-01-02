#ifndef RABCL__COMPONENT__DAMIAO_MOTOR_HPP_
#define RABCL__COMPONENT__DAMIAO_MOTOR_HPP_

#include <cstdint>

#include "rabcl/component/can_motor_base.hpp"

namespace rabcl
{
// 型番で違うのは、値の範囲とギア比だけ
enum class DamiaoModel : uint8_t {DM2325, DM3507, DM4310};

// DAMIAO のモータ。動かし方は MIT と VELOCITY（モータ側の設定と合わせる）
class DamiaoMotor : public CanMotorBase
{
public:
  DamiaoMotor(const CanMotorConfig & config, DamiaoModel model);

  // 速度モードでは、0x200 を足した ID も 11 bit 以内。
  // フィードバックの先頭バイトは ID と状態が重なるので、状態を読めなくなる ID
  // （下位 8 bit のビット 4 かビット 7 が 1。0x10〜0x1F や 0x80 以上など）も使えない
  bool IsValid() const override;
  void EncodeWakeUp(CanMotorFrame & out) const override;
  bool EncodeDisable(CanMotorFrame & out) const override;
  // ゲイン 0 の MIT を送る。MIT で動かすモータ用
  void EncodeIdle(CanMotorFrame & out) const override;
  // 止めていなければ、いつも必要（電源が入り直しても、また動けるように）
  bool NeedsWakeUp(const JointStatus & status) const override;

private:
  bool Supports(ControlMode mode) const override;
  bool EncodeMotor(const JointCommand & command, CanMotorFrame & out) const override;
  bool DecodeMotor(const uint8_t data[8], MotorState & state) const override;

  DamiaoModel model_;
};
}  // namespace rabcl

#endif  // RABCL__COMPONENT__DAMIAO_MOTOR_HPP_
