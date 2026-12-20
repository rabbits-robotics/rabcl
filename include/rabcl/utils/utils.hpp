#ifndef RABCL__UTILS__UTILS_HPP_
#define RABCL__UTILS__UTILS_HPP_

#include <cmath>
#include <cstdint>

namespace rabcl
{
class Utils
{
public:
  static void DegToRad(double deg, double & rad);
  static double DegToRad(double deg);

  static void RadToDeg(double rad, double & deg);
  static double RadToDeg(double rad);

  static double ShortestPathMultiTurn(
    double current, double target,
    double full_rotation = 2.0 * M_PI);

  // 角度を [-pi, pi) に正規化する
  static float WrapPi(float angle);

  // ベクトル (x, y) の大きさを max_norm までに縮める（向きは保つ）。
  // max_norm が 0 以下のとき、どれかが有限でないときは (0, 0) にする
  static void LimitNorm(double & x, double & y, double max_norm);

  static void SetRandomSeed(uint32_t seed);
  static uint32_t Random();
  static float RandomFloat(float min, float max);
};
}  // namespace rabcl

#endif  // RABCL__UTILS__UTILS_HPP_
