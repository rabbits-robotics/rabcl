#ifndef RABCL__COMPONENT__CAN_MOTOR_BASE_HPP_
#define RABCL__COMPONENT__CAN_MOTOR_BASE_HPP_

#include <cstdint>

#include "rabcl/utils/joint.hpp"

namespace rabcl
{
// CAN の標準フレーム 1 つ。長さはいつも 8 バイト
struct CanMotorFrame
{
  uint32_t id;
  uint8_t data[8];
};

struct CanMotorConfig
{
  uint32_t command_id;
  uint32_t feedback_id;
  ControlMode mode;
  float sign = 1.0f;         // 関節 = sign × モータ + zero_offset
  float zero_offset = 0.0f;  // [rad]
  bool wrap_angle = false;   // 関節角を ±π に畳む
};

// CAN でつなぐモータ 1 つの、関節の値とバイト列の変換。メーカーごとに派生クラスを作る。
// 変換だけを行い、最後に受けた値や途絶は持たない（CAN を送受信する側が JointStatus で持つ）
class CanMotorBase
{
public:
  explicit CanMotorBase(const CanMotorConfig & config);
  virtual ~CanMotorBase() = default;

  // 設定が使えるか。起動時に見る。動かし方に対応し、ID が 11 bit 以内、sign が +1 か -1
  virtual bool IsValid() const;
  const CanMotorConfig & GetConfig() const;

  // 向きとゼロ点はここで直す。対応していない動かし方なら false で、out は変えない
  bool EncodeCommand(const JointCommand & command, CanMotorFrame & out) const;
  bool DecodeFeedback(const uint8_t data[8], MotorState & state) const;

  // モータを起こす。DAMIAO はイネーブル、LK は状態の読み出し
  virtual void EncodeWakeUp(CanMotorFrame & out) const = 0;
  // 止める。止めた関節に送り続ける。止める指令が無いモータなら false で、out は変えない
  virtual bool EncodeDisable(CanMotorFrame & out) const = 0;
  // トルクを出さず、フィードバックだけ続ける
  virtual void EncodeIdle(CanMotorFrame & out) const = 0;
  // EncodeWakeUp を送る必要があるか
  virtual bool NeedsWakeUp(const JointStatus & status) const = 0;

protected:
  static constexpr uint32_t STANDARD_ID_MAX = 0x7FF;  // 標準フレームの ID は 11 bit

private:
  virtual bool Supports(ControlMode mode) const = 0;
  // ここから下は、モータの向きとゼロ点で受け渡す
  virtual bool EncodeMotor(const JointCommand & command, CanMotorFrame & out) const = 0;
  virtual bool DecodeMotor(const uint8_t data[8], MotorState & state) const = 0;

  CanMotorConfig config_;
};
}  // namespace rabcl

#endif  // RABCL__COMPONENT__CAN_MOTOR_BASE_HPP_
