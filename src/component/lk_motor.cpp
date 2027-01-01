#include "rabcl/component/lk_motor.hpp"

#include "rabcl/interface/can.hpp"
#include "rabcl/utils/type.hpp"

namespace rabcl
{
LkMotor::LkMotor(const CanMotorConfig & config)
: CanMotorBase(config)
{
}

void LkMotor::EncodeWakeUp(CanMotorFrame & out) const
{
  out.id = GetConfig().command_id;
  Can::PrepareLKMotorReadMotorState2(out.data);
}

bool LkMotor::EncodeDisable(CanMotorFrame & /*out*/) const
{
  return false;
}

void LkMotor::EncodeIdle(CanMotorFrame & out) const
{
  out.id = GetConfig().command_id;
  Can::PrepareLKMotorReadMotorState2(out.data);
}

bool LkMotor::NeedsWakeUp(const JointStatus & status) const
{
  return status.rx_count == 0 || status.stale;
}

bool LkMotor::Supports(ControlMode mode) const
{
  return mode == ControlMode::TORQUE;
}

bool LkMotor::EncodeMotor(const JointCommand & command, CanMotorFrame & out) const
{
  out.id = GetConfig().command_id;
  Can::PrepareLKMotorTorqueCmd(static_cast<int16_t>(command.torque), out.data);  // 小数は切り捨て
  return true;
}

bool LkMotor::DecodeMotor(const uint8_t data[8], MotorState & state) const
{
  MotorInfo info = {};
  Can::ParseLKMotorFeedback(data, info);
  state.position = info.position_;
  state.velocity = info.velocity_;
  state.effort = info.current_;
  state.temperature = info.temperature_;
  state.error = 0;
  state.enabled = true;
  state.fault = false;
  return true;
}
}  // namespace rabcl
