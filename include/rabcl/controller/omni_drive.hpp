#ifndef RABCL__CONTROLLER__OMNI_DRIVE_HPP_
#define RABCL__CONTROLLER__OMNI_DRIVE_HPP_

#include <cstdint>

namespace rabcl
{
class OmniDrive
{
public:
  OmniDrive(double wheel_d, double body_d);
  ~OmniDrive();
  void CalcVel(
    double cmd_vel_x, double cmd_vel_y, double cmd_vel_z,
    double & front_right, double & front_left, double & back_right, double & back_left,
    double offset_rot = 0.0) const;
  // 4 輪の角速度 [rad/s] から、車体の速度（vel_x, vel_y [m/s]、vel_z [rad/s]）を最小二乗で出す。
  // CalcVel（offset_rot = 0）の逆。4 輪が矛盾していても有限の値を返す
  void CalcBodyVel(
    double front_right, double front_left, double back_right, double back_left,
    double & vel_x, double & vel_y, double & vel_z) const;

private:
  double wheel_d_;
  double body_d_;
};
}  // namespace rabcl

#endif  // RABCL__CONTROLLER__OMNI_DRIVE_HPP_
