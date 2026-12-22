#ifndef RABCL__CONTROLLER__MOTION_SEQUENCE_HPP_
#define RABCL__CONTROLLER__MOTION_SEQUENCE_HPP_

#include <vector>

namespace rabcl
{
// 1 段 = 1 つのチャンネルを、delta だけ rate の速さで動かし、そのあと hold の間止める
struct MotionStep
{
  int channel;  // 動かす対象の番号（0 〜 チャンネルの数 − 1）
  float delta;  // 動かす量。0 なら、動かさずに hold の間待つ
  float rate;   // 動かす速さ（正。単位は delta の毎秒）
  float hold;   // 動かしたあとに止める時間 [s]
};

// 「動かして止める」の並びを、時刻で進める。モータ単体の試験やゲインの調整で、決まった動きを流すのに使う。
// - チャンネルは、ただの番号（関節の位置、車体の速度など、何を動かすかは使う側が決める）
// - 出すのは、始めからの移動量（offset）と、いまの速さ（velocity）。始めの値は使う側が足す
// - 使えない段（チャンネルが範囲の外、値が有限でない、動かすのに速さが 0 以下、止める時間が負、
//   長さが MIN_STEP_TIME より短い）は飛ばす
// - 並びを repeat 回繰り返す。0 以下なら、止めるまで繰り返す。使える段が 1 つも無ければ、最初から終わっている
class MotionSequence
{
public:
  static constexpr double MIN_STEP_TIME = 1e-3;  // 段の長さ（動かす + 止める）の下限 [s]

  MotionSequence(const std::vector<MotionStep> & steps, int channel_count, int repeat);
  // dt [s] だけ進める。0 以下 / 有限でないときは、何もしない。dt が段より長くても、量を超えない。
  // 並び 1 周より長い dt は、周の単位でまとめて進める（どれだけ大きくても、かかる時間は段の数まで）
  void Update(float dt);
  // 始めからの、そのチャンネルの移動量。channel が範囲の外なら 0
  double offset(int channel) const;
  // いまの速さ。動かしている段のチャンネルだけ ±rate、ほかと、止めている間は 0
  float velocity(int channel) const;
  int step() const {return index_;}        // いまの段（並びの中の番号）。終わったあとは、最後に流した段
  int cycle() const {return cycle_;}       // 何周目か（0 始まり）。終わったあとは、繰り返した回数
  int started() const {return started_;}   // 始めた段の数（通し）。段が変わったことを知るのに使う
  float step_time() const {return static_cast<float>(time_);}  // いまの段が始まってからの時間 [s]
  bool moving() const;                     // いまの段が、動かしている途中か（止めている間と、終わったあとは false）
  bool finished() const {return finished_;}
  void Reset();

  static bool Valid(const MotionStep & step, int channel_count);

private:
  static double MoveTime(const MotionStep & step);
  void Start();
  void Advance();
  void SkipCycles();

  std::vector<MotionStep> steps_;
  int channel_count_;
  int repeat_;
  std::vector<double> completed_;  // 終わった段の移動量の合計（チャンネルごと）
  std::vector<double> cycle_net_;  // 並び 1 周の移動量（チャンネルごと）
  double cycle_time_ = 0.0;        // 並び 1 周の長さ [s]
  int cycle_steps_ = 0;            // 並び 1 周の、使える段の数
  int index_ = 0;
  int cycle_ = 0;
  int started_ = 0;
  double time_ = 0.0;
  bool finished_ = true;
};
}  // namespace rabcl

#endif  // RABCL__CONTROLLER__MOTION_SEQUENCE_HPP_
