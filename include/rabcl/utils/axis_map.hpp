#ifndef RABCL__UTILS__AXIS_MAP_HPP_
#define RABCL__UTILS__AXIS_MAP_HPP_

namespace rabcl
{

// センサの軸から機体の軸への対応（軸の並べ替えと符号）。out[i] = sign[i] * in[index[i]]
// ジャイロと加速度のように、同じ向きに付いたセンサの値には、同じ対応を使う
struct AxisMap
{
  int index[3];
  float sign[3];

  // in と out は別の配列にすること
  constexpr void Apply(const float in[3], float out[3]) const
  {
    for (int i = 0; i < 3; ++i) {
      out[i] = sign[i] * in[index[i]];
    }
  }

  // index が 0, 1, 2 の並べ替えで、sign が ±1 で、右手系のまま（鏡映でない）なら true。
  // 鏡映（軸を 1 本だけ反転、2 本の入れ替えだけ、など）は、回転の向きが合わなくなる
  constexpr bool IsValid() const
  {
    bool used[3] = {false, false, false};
    float sign_product = 1.0f;
    for (int i = 0; i < 3; ++i) {
      if (index[i] < 0 || index[i] > 2 || used[index[i]]) {
        return false;
      }
      used[index[i]] = true;
      if (sign[i] != 1.0f && sign[i] != -1.0f) {
        return false;
      }
      sign_product *= sign[i];
    }
    // 並べ替えの符号。順送り（0,1,2 / 1,2,0 / 2,0,1）は +1、それ以外は −1
    const bool cyclic = index[1] == (index[0] + 1) % 3 && index[2] == (index[1] + 1) % 3;
    const float permutation_sign = cyclic ? 1.0f : -1.0f;
    return permutation_sign * sign_product > 0.0f;
  }
};

}  // namespace rabcl

#endif  // RABCL__UTILS__AXIS_MAP_HPP_
