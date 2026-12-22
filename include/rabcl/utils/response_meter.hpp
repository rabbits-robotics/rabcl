#ifndef RABCL__UTILS__RESPONSE_METER_HPP_
#define RABCL__UTILS__RESPONSE_METER_HPP_

#include <vector>

namespace rabcl
{
struct ResponseMeterConfig
{
  float settle_band;    // 最後の値の ± これ以内を「収まった」とする（信号の単位）
  float min_move_time;  // [s] 動かしている時間がこれより短いと、遅れを測らない
  // [s] 止めている間の、最後のこの長さの平均を「最後の値」とする。止める時間がこの 2 倍より短ければ、後ろ半分
  float final_window;
};

// 動く向きを正にそろえた値で返す（負の向きに動かした段でも、行き過ぎは正）
struct ResponseResult
{
  bool valid;            // 止めている間の標本があり、下の値を出せた（lag は lag_valid）
  bool lag_valid;        // 動かしている時間が足り、後ろ半分の標本の半分以上に目標があって、遅れを出せた
  float lag;             // 動かしている間の遅れ（目標 − 実際）。動きの後ろ半分の、目標のある標本の平均
  float final_value;     // 最後の値（向きをそろえる前の、信号そのままの値）
  float residual;        // 止めた時点の残り（最後の値 − 実際）
  float overshoot;       // 止めたあと、最後の値を越えた最大の量。越えなければ 0 以下
  float overshoot_time;  // その時刻（止めてから）[s]
  bool settled;          // 止めている時間の終わりに、幅の中に収まっている
  float settle_time;     // 止めてから、幅に入って出なくなるまでの時間 [s]。最初から幅の中なら 0
  int swings;            // 止めたあと、幅の外へ出た回数（前と反対の側へ出るたびに 1。行き過ぎて収まれば 1）
};

// 1 回の「動かして止める」の応答を測る。目標と実際の値を、時刻つきで受け取る。
// 角度は、つないだ値（±π で折り返さない値）を渡す。
// 「最後の値」を、止めている間の最後の平均にしているので、目標の無い信号（IMU の向きなど）でも、
// 行き過ぎと収まりを測れる
class ResponseMeter
{
public:
  explicit ResponseMeter(const ResponseMeterConfig & config);
  // 段の始まりに呼ぶ。direction: 動く向き（負なら負、それ以外は正）
  void Begin(float direction);
  // t [s]: 増えていく時刻。target: 目標（無ければ NaN）。moving: 動かしている間は true、止めている間は false
  void Add(double t, float target, float actual, bool moving);
  ResponseResult Result() const;

private:
  struct Sample
  {
    double t;
    float target;
    float actual;
  };

  ResponseMeterConfig config_;
  float direction_ = 1.0f;
  std::vector<Sample> moving_;
  std::vector<Sample> holding_;
};
}  // namespace rabcl

#endif  // RABCL__UTILS__RESPONSE_METER_HPP_
