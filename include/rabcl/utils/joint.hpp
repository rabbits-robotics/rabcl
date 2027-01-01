#ifndef RABCL__UTILS__JOINT_HPP_
#define RABCL__UTILS__JOINT_HPP_

#include <cstdint>

namespace rabcl
{
// モータの動かし方。関節の表で 1 つ選ぶ
enum class ControlMode : uint8_t {MIT, VELOCITY, TORQUE};

// 制御からモータへの指示。関節の向きとゼロ点で書く。動かし方で使う値だけを入れる
struct JointCommand
{
  float position = 0.0f;  // [rad]
  float velocity = 0.0f;  // [rad/s]
  float torque = 0.0f;    // DAMIAO は [Nm]、LK は指令値（0.01 A 単位）
  float kp = 0.0f;
  float kd = 0.0f;
};

// フィードバック 1 つから読み取れるもの。関節の向きとゼロ点
struct MotorState
{
  float position = 0.0f;     // [rad]
  float velocity = 0.0f;     // [rad/s]
  float effort = 0.0f;       // DAMIAO はトルク [Nm]、LK は電流 [A]
  float temperature = 0.0f;  // [℃] DAMIAO はロータ
  uint8_t error = 0;         // メーカーの状態コード。LK は 0
  bool enabled = false;
  bool fault = false;
};

// 関節 1 つの、いまの状態。CAN を送受信する側が持ち、制御に渡す
struct JointStatus
{
  MotorState state;          // 最後に受けたフィードバック
  uint32_t rx_count = 0;     // 起動から受けた枚数
  uint32_t fresh_count = 0;  // 最初か、途絶からの復帰から数えた枚数
  bool stale = false;        // フィードバックの途絶
  bool tripped = false;      // 止めた
  bool enable_edge = false;  // イネーブルが切 → 入になった。制御が使ったら消す
};

enum class JointAction : uint8_t
{
  SKIP,     // 何も送らない
  IDLE,     // トルクを出さず、フィードバックだけ続ける
  DISABLE,  // ディセーブルを送る
  COMMAND   // command を送る
};

// 「この関節に何を送るか」への、制御の出力
struct JointOutput
{
  JointAction action = JointAction::SKIP;
  JointCommand command;
  float target = 0.0f;            // 記録用。位置か、車輪は速度。トルクは command.torque
  bool used_enable_edge = false;  // enable_edge を使ったので、消してよい
};
}  // namespace rabcl

#endif  // RABCL__UTILS__JOINT_HPP_
