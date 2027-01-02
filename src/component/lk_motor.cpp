#include "rabcl/component/lk_motor.hpp"

#include <algorithm>
#include <cmath>

#include "rabcl/interface/can.hpp"
#include "rabcl/utils/type.hpp"

namespace rabcl
{
namespace
{
constexpr uint8_t COMMAND_MOTOR_OFF = 0x80;
constexpr float TORQUE_RAW_MAX = 32767.0f;
}  // namespace

LkMotor::LkMotor(const CanMotorConfig & config)
: CanMotorBase(config)
{
}

void LkMotor::EncodeWakeUp(CanMotorFrame & out) const
{
  out.id = GetConfig().command_id;
  Can::PrepareLKMotorReadMotorState2(out.data);
}

bool LkMotor::EncodeDisable(CanMotorFrame & out) const
{
  out.id = GetConfig().command_id;
  Can::PrepareLKMotorMotorOff(out.data);
  return true;
}

void LkMotor::EncodeIdle(CanMotorFrame & out) const
{
  out.id = GetConfig().command_id;
  Can::PrepareLKMotorReadMotorState2(out.data);
}

bool LkMotor::NeedsWakeUp(const JointStatus & status) const
{
  return !status.tripped && (status.rx_count == 0 || status.stale);
}

bool LkMotor::Supports(ControlMode mode) const
{
  return mode == ControlMode::TORQUE;
}

bool LkMotor::EncodeMotor(const JointCommand & command, CanMotorFrame & out) const
{
  out.id = GetConfig().command_id;
  // int16 を超えると向きが逆になるので、範囲で切る。数でない値は 0。小数は切り捨て
  const float torque = std::isfinite(command.torque) ?
    std::clamp(command.torque, -TORQUE_RAW_MAX, TORQUE_RAW_MAX) : 0.0f;
  Can::PrepareLKMotorTorqueCmd(static_cast<int16_t>(torque), out.data);
  return true;
}

bool LkMotor::DecodeMotor(const uint8_t data[8], MotorState & state) const
{
  if (data[0] == COMMAND_MOTOR_OFF) {
    return false;
  }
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
