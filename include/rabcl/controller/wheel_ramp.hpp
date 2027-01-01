#ifndef RABCL__CONTROLLER__WHEEL_RAMP_HPP_
#define RABCL__CONTROLLER__WHEEL_RAMP_HPP_

namespace rabcl
{
struct WheelRampConfig
{
  float accel;        // [rad/s²] 車輪の加速の上限。0 以下なら制限しない（指令をそのまま通す）
  float rot_to_body;  // 4 輪の速度の平均 [rad/s] に掛けて、車体の旋回 [rad/s] にする係数。符号も含める
                      // （OmniDrive なら wheel_d / body_d。旋回の符号を反転して渡している機体は負にする）
};

// オムニ 4 輪の速度の指令を、車輪に送る直前でなだらかにする。首 Yaw を持つ機体のために、
// なだらかにしたあとの指令から、車体の旋回、胴体の向きを追うかどうか、首 Yaw の速度の目標も出す。
// - 4 輪の変化を同じ割合で縮める。いちばん大きく変わる車輪の変化が accel × dt になる
//   （車輪ごとに別々に制限すると、変化の小さい車輪が先に着いて、途中の進む向きがずれる）
// - 車輪の上限で縮めたあとの指令に掛ける。指令を 0 にすれば、すぐ下がり始める
// - 車体の旋回は、4 輪の平均から出す（並進の分は 4 輪の和が 0 なので、平均に出ない）
// - 無限回転のモードを切ったあとも、車輪の旋回の分が目標に着くまでは、胴体は回り続ける。
//   その間は胴体の向きを追い続ける（切った瞬間に追うのをやめると、回り残った分だけ視点がずれる）
// - 車輪が動けない間は、値を 0 に戻す（動けるようになった最初の指令は 0 から上がる）
// SetMode は制御の周期ごと、Update は車輪の指令を作るたびに呼ぶ。別々のタスクから呼ぶなら、呼ぶ側で排他する
class WheelRamp
{
public:
  static constexpr int WHEEL_COUNT = 4;

  explicit WheelRamp(const WheelRampConfig & config);
  // spin: 無限回転のモード（指令が途絶えている間は false を渡す）。powered: 車輪が動ける
  void SetMode(bool spin, bool powered);
  // target: なだらかにする前の 4 輪の速度の指令 [rad/s]。有限でない値は 0 として扱う。
  // dt [s] が 0 以下 / 有限でないときは、値を変えない（accel が 0 以下のときは、目標へ動く）
  void Update(const float target[WHEEL_COUNT], float dt);
  // なだらかにした指令 [rad/s]。index が範囲の外なら 0
  float GetWheel(int index) const;
  // なだらかにした指令から出した、車体の旋回 [rad/s]
  float GetWz() const;
  // 胴体の向きを追うか。無限回転のモードが入っている、または切ったあとで車輪の旋回の分がまだ目標に着いていない
  bool IsTrackingYaw() const {return spin_ || settling_;}
  // 首 Yaw の速度の目標 [rad/s]。胴体の向きを追っている間は −GetWz()、それ以外は 0
  // （車輪が動けない間は、値を 0 に戻しているので 0）
  float GetYawRateTarget() const;
  void Reset();

private:
  // 車輪の旋回の分（4 輪の平均）が、目標にこれより近ければ「着いた」とする [rad/s]
  static constexpr float SETTLE_TOLERANCE = 1e-3f;

  float Mean() const;

  WheelRampConfig config_;
  float wheel_[WHEEL_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f};
  bool spin_ = false;
  bool settling_ = false;  // 無限回転のモードを切ったあと、車輪の旋回の分がまだ目標に着いていない
  bool powered_ = false;
};
}  // namespace rabcl

#endif  // RABCL__CONTROLLER__WHEEL_RAMP_HPP_
