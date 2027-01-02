#ifndef RABCL__CONTROLLER__NECK_CONTROLLER_HPP_
#define RABCL__CONTROLLER__NECK_CONTROLLER_HPP_

#include <cstdint>

#include "rabcl/controller/angle_pid.hpp"
#include "rabcl/controller/body_attitude.hpp"
#include "rabcl/controller/gimbal.hpp"
#include "rabcl/utils/joint.hpp"

namespace rabcl
{
struct NeckConfig
{
  AnglePidConfig yaw_pid;     // 出力はモータのトルクの単位（LK なら 0.01 A 単位の指令値）
  float yaw_ramp_rate;        // [rad/s] 関節角の目標が動く速さの上限
  uint32_t yaw_settle_count;  // この枚数のフィードバックが来るまで、トルクを出さない（電源を入れた直後の角度は当てにならない）
  float pitch_min;            // [rad] 関節角の可動域
  float pitch_max;            // [rad]
  float pitch_gravity_ff;     // [Nm] 重力の補償。pitch_gravity_ff × sin(今の関節角) を足す
  float dt_max_s;             // [s] 前回からの経過時間の上限。長く空いても、目標が一度に動かない
};

// 視点の目標。角度は地面が基準。present が false（まだ目標が無い）なら、ほかの値は使わない
struct YawTarget
{
  bool present = false;
  float angle = 0.0f;  // [rad]
  float rate = 0.0f;   // [rad/s] 視点の指令が動く速さ。D 項の速度の目標に足す。使わないなら 0
  float kp = 0.0f;     // [出力 / rad]
  float kd = 0.0f;     // [出力 / (rad/s)]
};

struct PitchTarget
{
  bool present = false;
  float angle = 0.0f;  // [rad]
  float kp = 0.0f;     // [Nm/rad]
  float kd = 0.0f;     // [Nm·s/rad]
};

// 胴体の動き。視点を地面に留めるために、首は逆向きに動く。
// 首を胴体と一緒に回したいときは、向きを据え置き、速さを 0 にして渡す
struct BodyMotion
{
  Attitude attitude = {0.0f, 0.0f, 0.0f};
  float yaw_rate = 0.0f;  // [rad/s] attitude.yaw が動く速さ
};

// 首（胴体側から Yaw → Pitch の順に付いた 2 軸）の制御。Yaw はトルク、Pitch は MIT で動かす。
// 関節に指令を送る番が来るたびに呼び、返った出力をそのまま送る。
// 胴体の向きをどう求めたか、胴体がなぜ回っているかは知らない。
// 別のタスクから使うときの排他は、使う側で行う
class NeckController
{
public:
  explicit NeckController(const NeckConfig & config);

  // 設定が使えるか。起動時に見る
  bool IsValid() const;

  // 出力の target は、なだらかにしたあとの関節角の目標。
  // 止めた関節は、いつも DISABLE（Pitch も同じ）。
  // フィードバックが無い間と途絶中は SKIP、フィードバックがそろうまでと目標が無い間は IDLE。
  // そのあとの最初の指示は、いつも今の角度から始める
  JointOutput UpdateYaw(
    const YawTarget & target, const BodyMotion & body, const JointStatus & yaw, int64_t now_us);
  // フィードバックが無い間、途絶中、イネーブルの前は SKIP、目標が無い間は IDLE
  JointOutput UpdatePitch(
    const PitchTarget & target, const Attitude & body, const JointStatus & pitch) const;

private:
  NeckConfig config_;
  Gimbal gimbal_;
  AnglePid yaw_pid_;
  float yaw_ramp_ = 0.0f;       // [rad] なだらかにした関節角の目標
  int64_t yaw_last_us_ = 0;
  bool yaw_restart_ = true;     // 次の指示を、今の角度から始める
};
}  // namespace rabcl

#endif  // RABCL__CONTROLLER__NECK_CONTROLLER_HPP_
