#ifndef RABCL__MONITOR__JOINT_MONITOR_HPP_
#define RABCL__MONITOR__JOINT_MONITOR_HPP_

#include <cstdint>

#include "rabcl/utils/joint.hpp"

namespace rabcl
{
struct JointMonitorConfig
{
  int64_t timeout_us;             // フィードバックがこれより長く来なければ途絶
  float trip_effort = 0.0f;       // 大きさがこれを超えたら止める。0 以下なら見ない
  float trip_temperature = 0.0f;  // [℃] これを超えたら止める。0 以下なら見ない
  bool trip_on_fault = false;     // モータの異常で止める
};

// 関節 1 つの状態をまとめる。フィードバックの途絶、受けた枚数、イネーブルの切 → 入、止めるかどうか。
// 止めるかどうかを決めるだけで、ディセーブルは送る側が送る。止めたら、作り直すまで戻さない。
// 別のタスクから使うときの排他は、使う側で行う
class JointMonitor
{
public:
  explicit JointMonitor(const JointMonitorConfig & config);

  // 設定が使えるか。起動時に見る
  bool IsValid() const;

  // フィードバックを 1 枚受けるたびに呼ぶ
  void OnFeedback(const MotorState & state, int64_t now_us);
  // 決まった周期で呼ぶ。途絶したら state.enabled も落とす（戻ったときに、切 → 入になる）。
  // 一度も受けていない関節は、途絶にしない（rx_count が 0 のまま）
  void CheckTimeout(int64_t now_us);
  // 制御が enable_edge を使ったあとに呼ぶ
  void ClearEnableEdge();
  const JointStatus & GetStatus() const;

private:
  bool ShouldTrip(const MotorState & state) const;

  JointMonitorConfig config_;
  JointStatus status_;
  int64_t last_feedback_us_ = 0;
};
}  // namespace rabcl

#endif  // RABCL__MONITOR__JOINT_MONITOR_HPP_
