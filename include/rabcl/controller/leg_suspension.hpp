#ifndef RABCL__CONTROLLER__LEG_SUSPENSION_HPP_
#define RABCL__CONTROLLER__LEG_SUSPENSION_HPP_

#include <cstdint>

#include "rabcl/controller/body_posture.hpp"
#include "rabcl/controller/leg_damper.hpp"
#include "rabcl/utils/joint.hpp"

namespace rabcl
{
struct LegSuspensionConfig
{
  BodyPostureConfig posture;
  LegDamperConfig damper;
  float load_force;  // [N] 脚 1 本が支える荷重
  float dt_max_s;    // [s] 前回からの経過時間の上限。長く空いても、目標が一度に動かない
};

// 車高と傾きの指令。present が false（まだ指令が無い）なら、今の目標のまま動かない
struct PoseCommand
{
  bool present = false;
  float height = 0.0f;  // 0〜1
  float roll = 0.0f;    // [rad] 視点（首の先）から見た向き
  float pitch = 0.0f;   // [rad] 同上
};

// 4 本脚（4 節リンク）の制御。脚に指令を送る番が来るたびに呼び、返った出力をそのまま送る。
// 別のタスクから使うときの排他は、使う側で行う
class LegSuspension
{
public:
  static constexpr int LEG_COUNT = 4;

  explicit LegSuspension(const LegSuspensionConfig & config);

  // 設定が使えるか。起動時に見る
  bool IsValid() const;

  // leg: 0〜3。BodyPostureConfig の leg_azimuth と同じ並び。範囲の外なら SKIP。
  // neck_yaw [rad] は首 Yaw の今の関節角。
  // 止めた脚は、いつも DISABLE。イネーブルの前、フィードバックが無い間、途絶中は SKIP。
  // 最初と、イネーブルが切 → 入になったときは、今の角度から始める（勝手に動かない）
  JointOutput Update(
    int leg, const PoseCommand & pose, float neck_yaw, const JointStatus & status, int64_t now_us);

private:
  struct Leg
  {
    explicit Leg(const LegDamperConfig & config)
    : damper(config) {}
    LegDamper damper;
    int64_t last_us = 0;
    bool started = false;
  };

  LegSuspensionConfig config_;
  BodyPosture posture_;
  Leg legs_[LEG_COUNT];
};
}  // namespace rabcl

#endif  // RABCL__CONTROLLER__LEG_SUSPENSION_HPP_
