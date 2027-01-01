#ifndef RABCL__CONTROLLER__ANGLE_PID_HPP_
#define RABCL__CONTROLLER__ANGLE_PID_HPP_

namespace rabcl
{
struct AnglePidConfig
{
  float kp;                 // [出力 / rad]
  float ki;                 // [出力 / (rad·s)]
  float kd;                 // [出力 / (rad/s)]
  float output_max;         // 出力の絶対値の上限
  float integral_max;       // 積分の項（出力の単位）の絶対値の上限
  float integral_zone;      // [rad] 誤差の絶対値がこれより大きい間は、積分を進めない
  float integral_deadband;  // [rad] 誤差の絶対値がこれより小さい間は、積分を進めない
  float integral_vel_max;   // [rad/s] 実際の速度と速度の目標の差の絶対値がこれより大きい間は、積分を進めない
};

// 角度の PID。出力 = kp × 誤差 + 積分 − kd ×（実際の速度 − 速度の目標）。誤差は ±π に畳む。
// 速度の目標を渡すと、動く目標を追っている間に D 項が引き戻す力を出さない（渡さなければ 0 = ただの減衰）。
// 積分は、次の全部を満たすときだけ進める（満たさない間は、積もった分を持ち続ける）:
// - 誤差が integral_deadband 以上 integral_zone 以下（大きく動いた直後に積もらせない。静止摩擦と組み合わさって、
//   小さな誤差の周りを行ったり来たりしない）
// - 実際の速度と速度の目標の差が integral_vel_max 以下（目標へ向かって動いている間は、D 項の分だけ誤差が出る。
//   それを積もらせると、止まったあとに行き過ぎる）
// - 出力が上限に張り付いていない
class AnglePid
{
public:
  explicit AnglePid(const AnglePidConfig & config);
  // 上限で切ったあとの出力を返す。dt [s] が 0 以下なら、積分を進めない
  float Calc(float pos_target, float vel_target, float pos_actual, float vel_actual, float dt);
  void Reset();  // 積分を 0 に戻す（起動時、復帰時）
  // ゲインと上限を、動かしたまま差し替える。積もった積分は残し、新しい上限で切る
  void SetConfig(const AnglePidConfig & config);
  const AnglePidConfig & GetConfig() const {return config_;}
  float GetIntegral() const {return integral_;}

private:
  AnglePidConfig config_;
  float integral_ = 0.0f;  // 積分の項（出力の単位）
};
}  // namespace rabcl

#endif  // RABCL__CONTROLLER__ANGLE_PID_HPP_
