// 装填のステップ指令: モード（停止 / 正転 / 逆転）と時刻から「今サーボへ送る相対カウント」を決める。
// 1 セルのカウントが非整数（gamma: 4096 / 8 セル / 増速 3 = 170.67）でも端数が溜まらないよう、
// 目標カウントを実数で累積し round の差分を送る（171, 170, 171, …）。
// 押下エッジで 1 セルを保留し、前のステップから period_s 経っていれば出す。押し続けている間は period_s ごとに 1 セル。
// 保留はモードが STOP に戻っても残る（短く叩いても取りこぼさない）。途絶のときは Cancel で捨てる
#ifndef RABCL__CONTROLLER__FEEDER_HPP_
#define RABCL__CONTROLLER__FEEDER_HPP_

#include <cstdint>

namespace rabcl
{

struct FeederConfig
{
  float counts_per_cell;  // サーボのカウント / 1 セル
  float period_s;         // 1 セルの最短間隔 [s]
};

class Feeder
{
public:
  enum class Mode : uint8_t
  {
    STOP = 0,
    FORWARD = 1,
    REVERSE = 2,
  };

  explicit Feeder(const FeederConfig & config);

  // 毎 tick 呼ぶ。今送る相対ステップ数（0 = 送らない）。逆転は負
  int16_t Update(Mode mode, float now_s);
  void Cancel();  // 保留を捨てる（途絶）

  // 起動時の位相合わせ: サーボの絶対角 position（位置モードで読む）から一番近い穴までの相対ステップ。
  // 穴の位置 = phase_offset + k × counts_per_cell。半セル未満なら戻り、以上なら進む。結果は ±(counts_per_cell / 2) 以内。
  // セル数・送信済みカウントには数えない（装填ではない）
  int16_t AlignSteps(int32_t position, float phase_offset) const;
  // 同じく位相合わせだが、後ろの穴へ戻る。次の穴が tolerance 以内（静止時の残差程度）ならそこへ少し進む。
  // ジャム起因の再接続で噛んだ球の方へ 1 セル進まないため。結果は (−counts_per_cell, tolerance]
  int16_t AlignStepsBackward(int32_t position, float phase_offset, float tolerance) const;

  float GetTargetCounts() const {return target_;}
  int32_t GetSentCounts() const {return sent_;}
  int32_t GetCells() const {return cells_;}

private:
  static constexpr float PERIOD_TOLERANCE_S = 0.001f;  // float の時刻差の誤差吸収（tick 10 ms より十分小さい）

  FeederConfig config_;
  Mode last_mode_ = Mode::STOP;
  Mode pending_mode_ = Mode::STOP;
  bool pending_ = false;
  bool stepped_ = false;
  float last_step_s_ = 0.0f;
  float target_ = 0.0f;
  int32_t sent_ = 0;
  int32_t cells_ = 0;
};

}  // namespace rabcl

#endif  // RABCL__CONTROLLER__FEEDER_HPP_
