#ifndef RABCL__CONTROLLER__OMNI_CHASSIS_HPP_
#define RABCL__CONTROLLER__OMNI_CHASSIS_HPP_

#include <cstdint>

#include "rabcl/controller/omni_drive.hpp"
#include "rabcl/controller/wheel_ramp.hpp"
#include "rabcl/utils/joint.hpp"

namespace rabcl
{
struct OmniChassisConfig
{
  double wheel_d;         // [m] 車輪の直径
  double body_d;          // [m] 車輪の接地点の配置の直径
  float rot_sign;         // OmniDrive に渡す旋回の符号（+1 か -1）。左回りの指令で右に回る機体は -1
  float chassis_vel_max;  // [m/s] 並進の上限（vx と vy の合成の大きさ）
  float chassis_rot_max;  // [rad/s] 旋回の指令の上限。無限回転の分は含まない
  float spin_speed;       // [rad/s] 無限回転の速さ。旋回の指令に足す
  float wheel_vel_max;    // [rad/s] 車輪 1 つの上限。超えるときは並進だけを縮めて、旋回を保つ
  float wheel_accel_max;  // [rad/s²] 車輪の加速の上限。0 以下なら制限しない
  float dt_max_s;         // [s] 前回からの経過時間の上限。長く空いても、速度が一度に変わらない
};

// 移動の指令。vx、vy は視点（首の先）から見た向き。指令が途絶えている間は、全部 0 と false を渡す
struct ChassisCommand
{
  float vx = 0.0f;  // [m/s]
  float vy = 0.0f;  // [m/s]
  float wz = 0.0f;  // [rad/s]
  bool spin = false;
};

// 4 輪の速度 [rad/s]。FR、FL、BR、BL の順
struct WheelSpeeds
{
  float value[WheelRamp::WHEEL_COUNT];
};

// オムニ 4 輪の足回りの制御。車輪に指令を送る番が来るたびに、Distribute → Update の順に呼び、
// 返った出力をそのまま送る。
// SetMode は制御の周期ごとに呼ぶ。別のタスクから使うときの排他は、使う側で行う（要るのは SetMode から下だけ）
class OmniChassis
{
public:
  explicit OmniChassis(const OmniChassisConfig & config);

  // 設定が使えるか。起動時に見る
  bool IsValid() const;

  // 指令を 4 輪の速度に分ける。上限もここで掛ける。neck_yaw [rad] は首 Yaw の今の関節角
  WheelSpeeds Distribute(const ChassisCommand & command, float neck_yaw) const;

  // spin: 無限回転のモード（指令が途絶えている間は false）。powered: 車輪が動ける
  void SetMode(bool spin, bool powered);
  // 4 輪の速度を goal へ近づけ、車輪 wheel（0〜3）への出力を返す。経過時間は 4 輪で共通。
  // 止めた車輪は、いつも DISABLE。フィードバックが無い間、途絶中、wheel が範囲の外なら SKIP。
  // どちらも、4 輪の速度は進めない
  JointOutput Update(
    int wheel, const WheelSpeeds & goal, const JointStatus & status, int64_t now_us);
  // 胴体の向きを追うか。無限回転中と、切ったあと車輪の旋回が収まるまでの間だけ true
  bool IsTrackingYaw() const;
  // 胴体の回る速さ [rad/s]。向きを追っていなければ 0
  float GetYawRate() const;

private:
  OmniChassisConfig config_;
  OmniDrive drive_;
  WheelRamp ramp_;
  int64_t last_us_ = 0;
  bool started_ = false;
};
}  // namespace rabcl

#endif  // RABCL__CONTROLLER__OMNI_CHASSIS_HPP_
