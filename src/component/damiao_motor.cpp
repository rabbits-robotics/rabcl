#include "rabcl/component/damiao_motor.hpp"

#include "rabcl/interface/can.hpp"
#include "rabcl/utils/type.hpp"

namespace rabcl
{
namespace
{
constexpr uint32_t VELOCITY_ID_OFFSET = 0x200;  // 速度モードの指令だけ、ID に足す
constexpr uint8_t STATE_ENABLED = 1;
constexpr uint8_t STATE_FAULT_MIN = 8;

// フィードバックの先頭バイトで、状態（上位 4 bit）に重なる ID のビット
uint8_t IdBitsInState(uint32_t command_id)
{
  return static_cast<uint8_t>((command_id >> 4) & 0x0F);
}

struct ModelRange
{
  float pmax;
  float vmax;
  float tmax;
  float feedback_gear_ratio;  // フィードバックの角度がモータ軸の型番だけ、ギア比で割る
};

ModelRange RangeOf(DamiaoModel model)
{
  switch (model) {
    case DamiaoModel::DM2325:
      return {Can::DM2325_PMAX, Can::DM2325_VMAX, Can::DM2325_TMAX, Can::DM2325_GR};
    case DamiaoModel::DM3507:
      return {Can::DM3507_PMAX, Can::DM3507_VMAX, Can::DM3507_TMAX, 1.0f};
    case DamiaoModel::DM4310:
      break;
  }
  return {Can::DM4310_PMAX, Can::DM4310_VMAX, Can::DM4310_TMAX, 1.0f};
}
}  // namespace

DamiaoMotor::DamiaoMotor(const CanMotorConfig & config, DamiaoModel model)
: CanMotorBase(config), model_(model)
{
}

bool DamiaoMotor::IsValid() const
{
  const CanMotorConfig & config = GetConfig();
  // イネーブルと異常を見分けるビットに、ID が重なってはいけない
  const bool readable =
    (IdBitsInState(config.command_id) & (STATE_ENABLED | STATE_FAULT_MIN)) == 0;
  return CanMotorBase::IsValid() && readable &&
         (config.mode != ControlMode::VELOCITY ||
         VELOCITY_ID_OFFSET + config.command_id <= STANDARD_ID_MAX);
}

void DamiaoMotor::EncodeWakeUp(CanMotorFrame & out) const
{
  out.id = GetConfig().command_id;
  Can::PrepareDMMotorEnable(out.data);
}

bool DamiaoMotor::EncodeDisable(CanMotorFrame & out) const
{
  out.id = GetConfig().command_id;
  Can::PrepareDMMotorDisable(out.data);
  return true;
}

void DamiaoMotor::EncodeIdle(CanMotorFrame & out) const
{
  const ModelRange range = RangeOf(model_);
  out.id = GetConfig().command_id;
  Can::PrepareDMMotorMITCmd(
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, range.pmax, range.vmax, range.tmax, out.data);
}

bool DamiaoMotor::NeedsWakeUp(const JointStatus & status) const
{
  return !status.tripped;
}

bool DamiaoMotor::Supports(ControlMode mode) const
{
  return mode == ControlMode::MIT || mode == ControlMode::VELOCITY;
}

bool DamiaoMotor::EncodeMotor(const JointCommand & command, CanMotorFrame & out) const
{
  if (GetConfig().mode == ControlMode::VELOCITY) {
    out.id = VELOCITY_ID_OFFSET + GetConfig().command_id;
    Can::PrepareDMMotorVelocityCmd(command.velocity, out.data);
    return true;
  }
  const ModelRange range = RangeOf(model_);
  out.id = GetConfig().command_id;
  Can::PrepareDMMotorMITCmd(
    command.position, command.velocity, command.kp, command.kd, command.torque,
    range.pmax, range.vmax, range.tmax, out.data);
  return true;
}

bool DamiaoMotor::DecodeMotor(const uint8_t data[8], MotorState & state) const
{
  const ModelRange range = RangeOf(model_);
  MotorInfo info = {};
  Can::ParseDMMotorFeedback(
    data, info, range.pmax, range.vmax, range.tmax, range.feedback_gear_ratio);
  state.position = info.position_;
  state.velocity = info.velocity_;
  state.effort = info.torque_;
  state.temperature = info.temperature_;
  // 先頭バイトは「CAN ID の下位 8 bit | 状態 << 4」。ID が 16 以上だと、状態に ID のビット 4〜7 が混ざるので落とす。
  // 落としたビットは区別できない（ID 0x43 なら、過電圧 8 とロータの過熱 C が、どちらも 8 になる）
  const uint8_t id_bits = IdBitsInState(GetConfig().command_id);
  state.error = static_cast<uint8_t>(Can::DMFeedbackError(data) & ~id_bits);
  state.enabled = state.error == STATE_ENABLED;
  state.fault = state.error >= STATE_FAULT_MIN;
  return true;
}
}  // namespace rabcl
