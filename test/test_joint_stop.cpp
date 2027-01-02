// 止める流れを通しで見る: フィードバック → JointMonitor → 制御 → モータのクラス → CAN のフレーム
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include <gtest/gtest.h>

#include "rabcl/component/damiao_motor.hpp"
#include "rabcl/component/lk_motor.hpp"
#include "rabcl/controller/leg_suspension.hpp"
#include "rabcl/controller/neck_controller.hpp"
#include "rabcl/interface/can.hpp"
#include "rabcl/monitor/joint_monitor.hpp"

namespace rabcl
{
namespace
{
constexpr float PI = static_cast<float>(M_PI);
constexpr int64_t SLOT_US = 1000;
constexpr int WAKE_EVERY = 1000;     // この枠ごとに、起こす番が来る
constexpr int MONITOR_EVERY = 10;    // 途絶の判定は 100 Hz
constexpr int TRIP_SLOT = 1000;      // ここで熱くなる
constexpr int POWER_OFF_SLOT = 2000;
constexpr int POWER_ON_SLOT = 2500;
constexpr int END_SLOT = 5000;
constexpr uint8_t COOL = 40;
constexpr uint8_t HOT = 90;

JointMonitorConfig Limited()
{
  JointMonitorConfig config = {};
  config.timeout_us = 200000;
  config.trip_temperature = 80.0f;
  return config;
}

bool Same(const CanMotorFrame & a, const CanMotorFrame & b)
{
  return a.id == b.id && std::memcmp(a.data, b.data, sizeof(a.data)) == 0;
}

// CAN を送受信する側の代わり。1 枠に 1 枚ずつ送り、その返事を JointMonitor に入れる。
// control(status, now_us) は制御の出力、reply(frame, slot, data) は、モータが返事をしたら true
template<typename Control, typename Reply>
std::vector<CanMotorFrame> Simulate(const CanMotorBase & motor, Control control, Reply reply)
{
  JointMonitor monitor(Limited());
  std::vector<CanMotorFrame> sent;
  for (int slot = 0; slot < END_SLOT; ++slot) {
    const int64_t now_us = slot * SLOT_US;
    if (slot % MONITOR_EVERY == 0) {
      monitor.CheckTimeout(now_us);
    }
    const JointStatus status = monitor.GetStatus();
    CanMotorFrame frame = {};
    bool send = true;
    if (slot % WAKE_EVERY == 0 && motor.NeedsWakeUp(status)) {
      motor.EncodeWakeUp(frame);
    } else {
      const JointOutput output = control(status, now_us);
      if (output.used_enable_edge) {
        monitor.ClearEnableEdge();
      }
      switch (output.action) {
        case JointAction::SKIP: send = false; break;
        case JointAction::IDLE: motor.EncodeIdle(frame); break;
        case JointAction::DISABLE: send = motor.EncodeDisable(frame); break;
        case JointAction::COMMAND: send = motor.EncodeCommand(output.command, frame); break;
      }
    }
    if (!send) {
      sent.push_back({});
      continue;
    }
    sent.push_back(frame);
    uint8_t data[8];
    MotorState state;
    const bool powered = slot < POWER_OFF_SLOT || slot >= POWER_ON_SLOT;
    if (powered && reply(frame, slot, data) && motor.DecodeFeedback(data, state)) {
      monitor.OnFeedback(state, now_us);
    }
  }
  return sent;
}

// 熱くなったあとは、電源が切れて戻っても、止める指令だけを送り続ける
void ExpectStops(const CanMotorBase & motor, const std::vector<CanMotorFrame> & sent)
{
  CanMotorFrame disable = {};
  ASSERT_TRUE(motor.EncodeDisable(disable));
  int moving = 0;
  for (int slot = 1; slot < TRIP_SLOT; ++slot) {
    ASSERT_FALSE(Same(sent[slot], disable)) << slot;
    moving += sent[slot].id != 0 ? 1 : 0;
  }
  EXPECT_GT(moving, 900);
  for (int slot = TRIP_SLOT + 1; slot < END_SLOT; ++slot) {
    ASSERT_TRUE(Same(sent[slot], disable)) << slot;
  }
}
}  // namespace

TEST(JointStop, DamiaoLegStaysDisabled)
{
  CanMotorConfig motor_config = {};
  motor_config.command_id = 0x07;
  motor_config.feedback_id = 0x17;
  motor_config.mode = ControlMode::MIT;
  const DamiaoMotor motor(motor_config, DamiaoModel::DM4310);
  LegSuspensionConfig config = {};
  config.posture = {
    {0.041f, PI / 3.0f, 0.03975f, 0.060f, -0.026f, -0.049f, 0.0f, 0.0175f, 0.0383f, -0.044f,
      PI / 2.0f},
    0.06906f, 0.11527f, 0.164f, {-PI / 4.0f, PI / 4.0f, -3.0f * PI / 4.0f, 3.0f * PI / 4.0f}};
  config.damper = {3.0f, 0.15f, 0.08f, 0.05f, 0.25f, 0.0f, 4.0f};
  config.load_force = 17.0f;
  config.dt_max_s = 0.05f;
  LegSuspension legs(config);
  PoseCommand pose;
  pose.present = true;
  pose.height = 1.0f;

  CanMotorFrame enable = {};
  CanMotorFrame disable = {};
  motor.EncodeWakeUp(enable);
  motor.EncodeDisable(disable);
  bool enabled = false;
  const auto sent = Simulate(
    motor,
    [&](const JointStatus & status, int64_t now_us) {
      return legs.Update(0, pose, 0.0f, status, now_us);
    },
    [&](const CanMotorFrame & frame, int slot, uint8_t data[8]) {
      if (slot == POWER_ON_SLOT) {
        enabled = false;  // 電源が入り直すと、ディセーブルに戻る
      }
      enabled = Same(frame, enable) || (enabled && !Same(frame, disable));
      const uint8_t reply[8] = {
        static_cast<uint8_t>(0x07 | (enabled ? 0x10 : 0x00)), 0x80, 0x00, 0x80, 0x08, 0x00, COOL,
        slot >= TRIP_SLOT && slot < POWER_OFF_SLOT ? HOT : COOL};
      std::memcpy(data, reply, sizeof(reply));
      return true;
    });
  ExpectStops(motor, sent);
}

TEST(JointStop, LkNeckStaysOff)
{
  CanMotorConfig motor_config = {};
  motor_config.command_id = 0x141;
  motor_config.feedback_id = 0x141;
  motor_config.mode = ControlMode::TORQUE;
  const LkMotor motor(motor_config);
  NeckConfig config = {};
  config.yaw_pid = {3000.0f, 0.0f, 600.0f, 800.0f, 0.0f, 0.2f, 0.003f, 0.05f};
  config.yaw_ramp_rate = 10.0f;
  config.yaw_settle_count = 3;
  config.pitch_min = -0.25f;
  config.pitch_max = 0.5f;
  config.dt_max_s = 0.05f;
  NeckController neck(config);
  YawTarget target;
  target.present = true;
  target.angle = 1.0f;
  target.kp = 3000.0f;
  target.kd = 600.0f;

  const auto sent = Simulate(
    motor,
    [&](const JointStatus & status, int64_t now_us) {
      return neck.UpdateYaw(target, {}, status, now_us);
    },
    [&](const CanMotorFrame & frame, int slot, uint8_t data[8]) {
      // 止める指令には、同じ中身を返す。ほかは、温度と角度 0
      const uint8_t temperature = slot >= TRIP_SLOT && slot < POWER_OFF_SLOT ? HOT : COOL;
      const uint8_t reply[8] = {
        frame.data[0], frame.data[0] == 0x80 ? uint8_t{0} : temperature, 0, 0, 0, 0, 0, 0};
      std::memcpy(data, reply, sizeof(reply));
      return true;
    });
  ExpectStops(motor, sent);
}
}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
