#ifndef RABCL__CONTROLLER__LEG_DAMPER_HPP_
#define RABCL__CONTROLLER__LEG_DAMPER_HPP_

namespace rabcl
{
struct LegDamperConfig
{
  float kp;             // [Nm/rad] MIT の剛性（弱くして柔らかく）
  float kd;             // [Nm·s/rad] MIT の減衰
  float friction_ff;    // [Nm] 摩擦分。脚が動いている向きに足す（実際の摩擦より小さくする）
  float friction_dead;  // [rad/s] 速度の絶対値がこれ以下なら、摩擦分は 0（止まっているときの速度の読みの揺れで出さない）
  float friction_full;  // [rad/s] これ以上で摩擦分が friction_ff になる。friction_dead との間は直線
  float velocity_tau;   // [s] 速度をならす時定数（一次遅れ）。0 ならならさない
  float ramp_rate;      // [rad/s] 目標の移動速度の上限
};

// DAMIAO の MIT 指令の中身
struct MitCommand
{
  float pos;  // [rad]
  float vel;  // [rad/s]
  float kp;
  float kd;
  float tff;  // [Nm]
};

// 脚 1 本のアクティブダンパ: 目標角をランプで追いかけ、弱い kp / kd + tff の MIT 指令を作る。
// tff = 荷重分（load_torque、呼び出し側が「荷重 [N] × LegLinkage::DropJacobian(angle)」で作る）+ 摩擦分。
// 摩擦分 = friction_ff × s(v)。v はならした速度、s は不感帯つきの飽和（|v| ≤ friction_dead で 0、
// |v| ≥ friction_full で ±1、間は直線）で、符号は速度と同じ。摩擦は動きに逆らうので、打ち消す分は動いている向きに足す。
// 外から押されて動いた脚にも同じ向きに効くので、脚が譲りやすくなる。
// 摩擦分を実際の摩擦より大きくすると、脚が勝手に動き続ける。目標角との差は tff には使わない（差に効くのは kp だけ）
class LegDamper
{
public:
  explicit LegDamper(const LegDamperConfig & config);
  // dt [s] ごとに呼ぶ。dt <= 0 なら目標は動かさず、速度もならさない。load_torque [Nm] は荷重分のフィードフォワード
  MitCommand Update(float target, float angle, float vel, float dt, float load_torque);
  void Reset(float angle);  // 目標を現在角に合わせ、ならした速度を 0 に戻す（起動時、復帰時）
  float GetRampedTarget() const {return ramped_;}

private:
  LegDamperConfig config_;
  float ramped_ = 0.0f;
  float vel_filtered_ = 0.0f;  // [rad/s] ならした速度
};
}  // namespace rabcl

#endif  // RABCL__CONTROLLER__LEG_DAMPER_HPP_
