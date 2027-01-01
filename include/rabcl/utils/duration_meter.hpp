#ifndef RABCL__UTILS__DURATION_METER_HPP_
#define RABCL__UTILS__DURATION_METER_HPP_

#include <cstdint>

namespace rabcl
{
struct DurationStats
{
  uint32_t count;    // 測った回数
  uint32_t mean_us;  // 平均 [us]（小数は切り捨て）。0 回なら 0
  uint32_t max_us;   // 最大 [us]。0 回なら 0
};

// 処理にかかった時間を集める。時計は持たず、使う側が測った時間を受け取る。
// Take で、前の Take からあとの分を取り出す（起動直後の 1 回だけ長かった値が、ずっと最大に残らない）。
// 別のタスクから取り出すときの排他は、使う側で行う
class DurationMeter
{
public:
  // start_us、end_us [us]: 処理の始めと終わりの時刻。終わりが始めより前なら、数えない
  void Add(int64_t start_us, int64_t end_us);
  // 集めた分を返して、空に戻す
  DurationStats Take();

private:
  uint32_t count_ = 0;
  uint64_t sum_us_ = 0;
  uint32_t max_us_ = 0;
};
}  // namespace rabcl

#endif  // RABCL__UTILS__DURATION_METER_HPP_
