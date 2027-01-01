#ifndef RABCL__CONTROLLER__ANGLE_RATE_HPP_
#define RABCL__CONTROLLER__ANGLE_RATE_HPP_

namespace rabcl
{
struct AngleRateConfig
{
  float tau;       // [s] 速さをならす時定数。0 以下なら、ならさない
  float rate_max;  // [rad/s] 速さの絶対値の上限。0 以下なら、切らない
};

// 角度の列から、動く速さを出す。差分（±π に畳む）÷ dt を、1 次のローパスでならす。
// 指令の角度を、速度の目標（フィードフォワード）にするのに使う。
// - 上限は、ならした値そのものに掛ける（上限を超える入力が続いたあと、止めたらすぐ下がり始める）
// - 角度が有限でないときは、何も変えない。dt が 0 以下 / 有限でないときは、速さを変えずに、角度だけ覚える
//   （次の 1 回が、その間の動きをまとめて差分にしない）
class AngleRate
{
public:
  explicit AngleRate(const AngleRateConfig & config);
  // angle [rad]、dt [s]（前回からの時間）。ならした速さ [rad/s] を返す。最初の 1 回は差分をとらない
  float Update(float angle, float dt);
  float GetRate() const {return rate_;}
  // 速さを 0 に戻し、前の角度も忘れる（次の 1 回は差分をとらない）
  void Reset();

private:
  AngleRateConfig config_;
  float prev_ = 0.0f;
  bool has_prev_ = false;
  float rate_ = 0.0f;
};
}  // namespace rabcl

#endif  // RABCL__CONTROLLER__ANGLE_RATE_HPP_
