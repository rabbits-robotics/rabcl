#include "rabcl/controller/omni_drive.hpp"

#include <cmath>

namespace rabcl
{
OmniDrive::OmniDrive(double wheel_d, double body_d)
{
  wheel_d_ = wheel_d;
  body_d_ = body_d;
}

OmniDrive::~OmniDrive()
{
    // NOP
}

void OmniDrive::CalcVel(
  double cmd_vel_x, double cmd_vel_y, double cmd_vel_z,
  double & front_right, double & front_left, double & back_right, double & back_left,
  double offset_rot) const
{
  double theta = std::atan2(cmd_vel_y, cmd_vel_x) + offset_rot;
  double norm = std::sqrt(std::pow(cmd_vel_x, 2) + std::pow(cmd_vel_y, 2));

    // rad/s = (m/s) * (rad) / (wheel_d)
  front_right = norm * std::sin(theta + M_PI * 1.25) * (2.0 * M_PI) / (M_PI * wheel_d_);
  front_left = norm * std::sin(theta - M_PI * 1.25) * (2.0 * M_PI) / (M_PI * wheel_d_);
  back_right = norm * std::sin(theta - M_PI * 0.25) * (2.0 * M_PI) / (M_PI * wheel_d_);
  back_left = norm * std::sin(theta + M_PI * 0.25) * (2.0 * M_PI) / (M_PI * wheel_d_);

    // rad/s = (rad/s) * (body_d / wheel_d)
  front_right += cmd_vel_z * body_d_ / wheel_d_;
  front_left += cmd_vel_z * body_d_ / wheel_d_;
  back_right += cmd_vel_z * body_d_ / wheel_d_;
  back_left += cmd_vel_z * body_d_ / wheel_d_;
}

void OmniDrive::CalcBodyVel(
  double front_right, double front_left, double back_right, double back_left,
  double & vel_x, double & vel_y, double & vel_z) const
{
  // CalcVel は、車輪 i について
  //   w_i = (2 / wheel_d) * (vel_x * sin(phi_i) + vel_y * cos(phi_i)) + vel_z * body_d / wheel_d
  // （phi = FR 1.25 pi, FL -1.25 pi, BR -0.25 pi, BL 0.25 pi）。3 つの列は直交するので、最小二乗の解は内積で出る
  const double s = std::sin(M_PI * 0.25);  // |sin(phi_i)| = |cos(phi_i)|
  const double sum_x = (-front_right + front_left - back_right + back_left) * s;  // sum w_i sin(phi_i)
  const double sum_y = (-front_right - front_left + back_right + back_left) * s;  // sum w_i cos(phi_i)
  const double mean = (front_right + front_left + back_right + back_left) / 4.0;
  vel_x = sum_x * wheel_d_ / 4.0;
  vel_y = sum_y * wheel_d_ / 4.0;
  vel_z = mean * wheel_d_ / body_d_;
}
}  // namespace rabcl
