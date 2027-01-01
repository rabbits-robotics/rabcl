// 胴体姿勢の推定: IMU は首の先（カメラ link）にあるので、IMU 姿勢から首の関節角を引いて胴体姿勢を得る。
// IMU 更新の合間はシャシの yaw 速度で yaw のみ積分して補う。
// yaw は「追う」「据え置く」を切り替えられる（gamma は無限回転中だけ追い、普通の旋回では首を胴体と一緒に回す）。
#ifndef RABCL__CONTROLLER__BODY_ATTITUDE_HPP_
#define RABCL__CONTROLLER__BODY_ATTITUDE_HPP_

namespace rabcl
{

// [rad]、REP-103（yaw: 左が正、pitch: 前が下がると正、roll: 右が下がると正）
struct Attitude
{
  float yaw;
  float pitch;
  float roll;
};

// 首の関節角 [rad]（yaw、pitch、roll の順に胴体側から）
struct NeckAngles
{
  float yaw;
  float pitch;
  float roll;
};

class BodyAttitude
{
public:
  // IMU 姿勢と、その計測時刻の首関節角から胴体姿勢を更新する（yaw は AnchorImu のオフセットを加える）
  void UpdateFromImu(const Attitude & imu, const NeckAngles & joint_at_imu_time);
  // IMU が使えるようになった（または再初期化された）とき: IMU の yaw 基準（モード投入時 = 0）を
  // 今の推定に合わせて繋ぐ。呼んだ直後の Get().yaw は変わらず、以後は IMU の変化分だけ追う
  void AnchorImu(const Attitude & imu, const NeckAngles & joint_at_imu_time);
  // シャシの yaw 速度 wz [rad/s] を dt [s] だけ積分する（yaw のみ）
  void UpdateFromChassisRate(float wz, float dt);
  // yaw を追うか（既定 true）。false の間は UpdateFromImu / UpdateFromChassisRate が yaw を変えない
  // （pitch / roll は追う）。false → true にすると、次の UpdateFromImu で AnchorImu と同じ繋ぎをしてから追う
  void SetYawTracking(bool enabled);
  bool IsTrackingYaw() const;
  Attitude Get() const;
  void Reset();

  // IMU の向きを、IMU の角速度 gyro（センサの座標。x 前、y 左、z 上 [rad/s]）で lead [s] だけ先へ進める。
  // IMU の値が遅れて届く分を補うのに使う（進めた値を UpdateFromImu / AnchorImu の両方に渡す）。
  // 進めるのは yaw と pitch（roll はそのまま）。lead が 0 以下 / 有限でない、角速度が有限でない、
  // 真上 / 真下を向いていて yaw が決まらないときは、進めない
  static Attitude Lead(const Attitude & imu, const float gyro[3], float lead);

private:
  Attitude body_ = {0.0f, 0.0f, 0.0f};
  float imu_yaw_offset_ = 0.0f;  // IMU の yaw に足して胴体の基準に合わせる量
  bool yaw_tracking_ = true;
  bool anchor_pending_ = false;  // 追跡を再開した直後: 次の IMU で繋ぐ
};

}  // namespace rabcl

#endif  // RABCL__CONTROLLER__BODY_ATTITUDE_HPP_
