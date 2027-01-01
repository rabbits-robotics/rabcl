// 姿勢の推定: ジャイロを積分して姿勢を進め、加速度から分かる傾きへ、決めた時定数で引き寄せる（相補フィルタ）。
//
// 座標は、x が前、y が左、z が上。姿勢は REP-103（Attitude と同じ）。
// 加速度は、センサが感じる力（止まっているとき、上向きに +1 g。水平なら (0, 0, +9.8) m/s^2）。
//
// 姿勢は、機体の軸から地面の軸（z が上）への回転のクォータニオン q で持つ。
//   up = (2(q1 q3 − q0 q2), 2(q0 q1 + q2 q3), q0^2 − q1^2 − q2^2 + q3^2)   推定している「上」（機体の軸）
//   a  = accel / |accel|                                                    測った「上」
//   e  = a × up                                                             2 つのずれ
//   w  = gyro − bias + e / time_constant_s
//   q  = normalize(q + 0.5 q ⊗ (0, w) dt)
//
// - 折れ点の周波数は 1 / (2π × 時定数)。これより遅い動きを加速度から、速い動きをジャイロから取る
// - e は「上」と直角なので、加速度の補正は、鉛直の軸まわりには回さない。Yaw はジャイロの積分で、
//   始めた時点が 0。引かれていないバイアスは、そのまま Yaw の流れになる
// - ただし、Get が返す Yaw（Z-Y-X の順の角度）は、傾いた姿勢のまま別の軸へ補正が入ると、少し動く
// - 引かれていないバイアスは、傾きの一定のずれになる。sin(ずれ) ＝ バイアス × 時定数
// - 加速度の乱れ（加減速、衝撃）は、時定数ぶんだけなまって姿勢に入る
#ifndef RABCL__CONTROLLER__ATTITUDE_FILTER_HPP_
#define RABCL__CONTROLLER__ATTITUDE_FILTER_HPP_

#include "rabcl/controller/body_attitude.hpp"

namespace rabcl
{

class AttitudeFilter
{
public:
  // time_constant_s: 加速度から分かる傾きへ引き寄せる時定数 [s]。0 以下は、引き寄せをしない。
  // Update の dt より短いときは、dt と同じとして扱う
  explicit AttitudeFilter(float time_constant_s);

  // gyro [rad/s]、accel [m/s^2] は、機体の軸。
  // 初期化の前: 加速度の大きさが 0.5 g 〜 1.5 g なら、その向きから Roll と Pitch を決める（Yaw は 0。dt は使わない）。
  //             範囲の外なら、何もしない
  // 初期化のあと: dt [s] だけ進める。dt が 0 以下なら何もしない
  // 入力に NaN や無限大があれば、その回は何もしない
  void Update(const float gyro[3], const float accel[3], float dt);
  void SetTimeConstant(float time_constant_s);
  void SetGyroBias(const float bias[3]);  // [rad/s] 機体の軸。gyro から引く。既定は 0
  Attitude Get() const;                   // [rad]。初期化の前は 0
  void GetRate(float rate[3]) const;      // [rad/s] 直前の Update で使った、バイアスを引いたあとの角速度
  bool IsInitialized() const {return initialized_;}
  void Reset();                           // 姿勢を捨てて、初期化の前に戻す（時定数とバイアスは残す）

private:
  float time_constant_s_;
  float bias_[3] = {0.0f, 0.0f, 0.0f};
  float rate_[3] = {0.0f, 0.0f, 0.0f};
  float q_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  bool initialized_ = false;
};

}  // namespace rabcl

#endif  // RABCL__CONTROLLER__ATTITUDE_FILTER_HPP_
