#include "rabcl/controller/body_posture.hpp"

#include <cmath>

namespace rabcl
{
namespace
{
float Clamp(float v, float lo, float hi)
{
  return v < lo ? lo : (v > hi ? hi : v);
}
}  // namespace

BodyPosture::BodyPosture(const BodyPostureConfig & config)
: config_(config), linkage_(config.linkage)
{
  // 設定の下がりがリンクの範囲（メカスト）を超えていたらメカストに丸める。
  // 丸めないと Inverse が解けず、車高 1 が最低車高に化けるなど黙って誤る
  config_.drop_min = Clamp(config_.drop_min, linkage_.GetDropMin(), linkage_.GetDropMax());
  config_.drop_max = Clamp(config_.drop_max, linkage_.GetDropMin(), linkage_.GetDropMax());
  theta_min_ = 0.0f;
  theta_max_ = config_.linkage.theta_max;
  linkage_.Inverse(config_.drop_min, theta_min_);
  linkage_.Inverse(config_.drop_max, theta_max_);
}

void BodyPosture::Solve(float height, float roll, float pitch, float yaw_offset, float out[4]) const
{
  const float h = Clamp(height, 0.0f, 1.0f);
  const float base = config_.drop_min + h * (config_.drop_max - config_.drop_min);
  // カメラ座標系で見た脚の方位角。傾きベクトル (roll, pitch) に対する脚位置の高さ変化が
  // tilt_radius × (sin(φ)·roll − cos(φ)·pitch)（小角度）。下がる側の脚は縮む（下がりが小さい）
  // 傾きの大きさを、首がどこを向いていても 4 脚が可動域に収まる値までに切る（向きは変えない）。
  // 脚は円状に並ぶので、一番高い脚と一番低い脚の差は最大で 2 × tilt_radius × 傾き（脚が傾きの向きに並ぶとき）。
  // これが車高の位置から縮められる量 base − drop_min に収まればよい。脚ごとに切ると 4 脚の目標が
  // 平面でなくなり、対角の 2 脚の荷重が抜ける。首の向きで切ると、首を回したときに傾きが変わる
  const float tilt = std::hypot(roll, pitch);
  float scale = 0.0f;
  if (std::isfinite(tilt) && tilt > 0.0f && config_.tilt_radius > 0.0f) {
    const float tilt_max = (base - config_.drop_min) / (2.0f * config_.tilt_radius);
    scale = tilt > tilt_max ? tilt_max / tilt : 1.0f;
  }
  float delta[4];
  float delta_max = 0.0f;
  for (int i = 0; i < 4; ++i) {
    const float phi = config_.leg_azimuth[i] - yaw_offset;
    // scale が 0 のときは roll / pitch（NaN かもしれない）を掛けない
    delta[i] = scale > 0.0f ?
      scale * config_.tilt_radius * (std::sin(phi) * roll - std::cos(phi) * pitch) : 0.0f;
    delta_max = (i == 0 || delta[i] > delta_max) ? delta[i] : delta_max;
  }
  for (int i = 0; i < 4; ++i) {
    // 片側下げ: 一番高くなる脚を車高の位置に置き、他の脚をその分だけ下げる。
    // しゃがみとリーンは同時に起きないので、可動域の下側を共用して車高を高く取れる。
    // 傾きを先に切っているので、ここのクランプは丸めの誤差の受け
    const float drop = Clamp(base + (delta[i] - delta_max), config_.drop_min, config_.drop_max);
    if (!linkage_.Inverse(drop, out[i])) {
      out[i] = (drop - config_.drop_min) < (config_.drop_max - drop) ? theta_min_ : theta_max_;
    }
  }
}
}  // namespace rabcl
