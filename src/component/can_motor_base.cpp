#include "rabcl/component/can_motor_base.hpp"

#include "rabcl/utils/utils.hpp"

namespace rabcl
{
namespace
{
constexpr uint32_t STANDARD_ID_MAX = 0x7FF;
}  // namespace

CanMotorBase::CanMotorBase(const CanMotorConfig & config)
: config_(config)
{
}

bool CanMotorBase::IsValid() const
{
  return Supports(config_.mode) &&
         config_.command_id <= STANDARD_ID_MAX && config_.feedback_id <= STANDARD_ID_MAX &&
         (config_.sign == 1.0f || config_.sign == -1.0f);
}

const CanMotorConfig & CanMotorBase::GetConfig() const
{
  return config_;
}

bool CanMotorBase::EncodeCommand(const JointCommand & command, CanMotorFrame & out) const
{
  if (!Supports(config_.mode)) {
    return false;
  }
  JointCommand motor = command;
  motor.position = config_.sign * (command.position - config_.zero_offset);
  motor.velocity = config_.sign * command.velocity;
  motor.torque = config_.sign * command.torque;
  return EncodeMotor(motor, out);
}

bool CanMotorBase::DecodeFeedback(const uint8_t data[8], MotorState & state) const
{
  MotorState decoded;
  if (!DecodeMotor(data, decoded)) {
    return false;
  }
  decoded.position = config_.sign * decoded.position + config_.zero_offset;
  if (config_.wrap_angle) {
    decoded.position = Utils::WrapPi(decoded.position);
  }
  decoded.velocity *= config_.sign;
  decoded.effort *= config_.sign;
  state = decoded;
  return true;
}
}  // namespace rabcl
