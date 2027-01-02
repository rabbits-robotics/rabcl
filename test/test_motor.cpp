#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include <gtest/gtest.h>

#include "rabcl/component/can_motor_base.hpp"
#include "rabcl/component/damiao_motor.hpp"
#include "rabcl/component/lk_motor.hpp"
#include "rabcl/interface/can.hpp"
#include "rabcl/utils/joint.hpp"
#include "rabcl/utils/type.hpp"

namespace rabcl
{
namespace
{
constexpr float PI = static_cast<float>(M_PI);

struct ModelCase
{
  DamiaoModel model;
  float pmax;
  float vmax;
  float tmax;
  float gear_ratio;  // フィードバックの角度だけに掛かる
};

const ModelCase MODELS[] = {
  {DamiaoModel::DM2325, Can::DM2325_PMAX, Can::DM2325_VMAX, Can::DM2325_TMAX, Can::DM2325_GR},
  {DamiaoModel::DM3507, Can::DM3507_PMAX, Can::DM3507_VMAX, Can::DM3507_TMAX, 1.0f},
  {DamiaoModel::DM4310, Can::DM4310_PMAX, Can::DM4310_VMAX, Can::DM4310_TMAX, 1.0f},
};

CanMotorConfig Config(uint32_t command_id, ControlMode mode)
{
  CanMotorConfig config = {};
  config.command_id = command_id;
  config.feedback_id = command_id + 0x10;
  config.mode = mode;
  config.sign = 1.0f;
  return config;
}

// どのバイトも必ず書かれることを見るため、使われない値で埋めておく
CanMotorFrame DirtyFrame()
{
  CanMotorFrame frame;
  frame.id = 0xDEAD;
  std::memset(frame.data, 0x5A, sizeof(frame.data));
  return frame;
}

bool SameBytes(const uint8_t a[8], const uint8_t b[8])
{
  return std::memcmp(a, b, 8) == 0;
}

// 範囲の -1.2 倍から 1.2 倍までを 11 点
float Sweep(int i, float max)
{
  return max * (-1.2f + 0.24f * static_cast<float>(i));
}

// DAMIAO のフィードバック 1 枚
void PackDamiao(uint8_t head, uint16_t pos, uint16_t vel, uint16_t torque, uint8_t data[8])
{
  data[0] = head;
  data[1] = static_cast<uint8_t>(pos >> 8);
  data[2] = static_cast<uint8_t>(pos & 0xFF);
  data[3] = static_cast<uint8_t>(vel >> 4);
  data[4] = static_cast<uint8_t>(((vel & 0x0F) << 4) | (torque >> 8));
  data[5] = static_cast<uint8_t>(torque & 0xFF);
  data[6] = 40;  // MOS
  data[7] = 55;  // ロータ
}

// LK のフィードバック 1 枚
void PackLk(uint16_t raw_position, uint8_t data[8])
{
  const uint8_t head[6] = {0xA1, 40, 0x9C, 0xFF, 0xB4, 0x00};  // 40 ℃、-100（-1 A）、180 dps
  std::memcpy(data, head, sizeof(head));
  data[6] = static_cast<uint8_t>(raw_position & 0xFF);
  data[7] = static_cast<uint8_t>(raw_position >> 8);
}
}  // namespace

TEST(DamiaoMotor, MitMatchesCan)
{
  for (const ModelCase & m : MODELS) {
    const DamiaoMotor motor(Config(0x07, ControlMode::MIT), m.model);
    for (int i = 0; i < 11 * 11 * 11 * 11 * 11; ++i) {
      JointCommand command;
      command.position = Sweep(i % 11, m.pmax);
      command.velocity = Sweep(i / 11 % 11, m.vmax);
      command.kp = Sweep(i / 121 % 11, Can::DM_KP_MAX);
      command.kd = Sweep(i / 1331 % 11, Can::DM_KD_MAX);
      command.torque = Sweep(i / 14641, m.tmax);
      uint8_t expected[8];
      Can::PrepareDMMotorMITCmd(
        command.position, command.velocity, command.kp, command.kd, command.torque,
        m.pmax, m.vmax, m.tmax, expected);
      CanMotorFrame frame = DirtyFrame();
      ASSERT_TRUE(motor.EncodeCommand(command, frame));
      ASSERT_EQ(frame.id, 0x07u);
      ASSERT_TRUE(SameBytes(frame.data, expected)) << "model " << static_cast<int>(m.model) <<
        " case " << i;
    }
  }
}

TEST(DamiaoMotor, VelocityMatchesCan)
{
  const DamiaoMotor motor(Config(0x43, ControlMode::VELOCITY), DamiaoModel::DM2325);
  for (const float velocity : {0.0f, 1.0f, -12.345f, 200.0f, -300.0f}) {
    JointCommand command;
    command.velocity = velocity;
    uint8_t expected[8];
    Can::PrepareDMMotorVelocityCmd(velocity, expected);
    CanMotorFrame frame = DirtyFrame();
    ASSERT_TRUE(motor.EncodeCommand(command, frame));
    EXPECT_EQ(frame.id, 0x243u);
    EXPECT_TRUE(SameBytes(frame.data, expected)) << velocity;
  }
}

TEST(DamiaoMotor, WakeDisableIdleMatchCan)
{
  for (const ModelCase & m : MODELS) {
    // 向きとゼロ点があっても、Idle はモータ角 0 のまま
    CanMotorConfig config = Config(0x43, ControlMode::MIT);
    config.sign = -1.0f;
    config.zero_offset = -0.2618f;
    const DamiaoMotor motor(config, m.model);
    uint8_t expected[8];

    Can::PrepareDMMotorEnable(expected);
    CanMotorFrame frame = DirtyFrame();
    motor.EncodeWakeUp(frame);
    EXPECT_EQ(frame.id, 0x43u);
    EXPECT_TRUE(SameBytes(frame.data, expected));

    Can::PrepareDMMotorDisable(expected);
    frame = DirtyFrame();
    EXPECT_TRUE(motor.EncodeDisable(frame));
    EXPECT_EQ(frame.id, 0x43u);
    EXPECT_TRUE(SameBytes(frame.data, expected));

    Can::PrepareDMMotorMITCmd(
      0.0f, 0.0f, 0.0f, 0.0f, 0.0f, m.pmax, m.vmax, m.tmax, expected);
    frame = DirtyFrame();
    motor.EncodeIdle(frame);
    EXPECT_EQ(frame.id, 0x43u);
    EXPECT_TRUE(SameBytes(frame.data, expected));
  }
}

// 速度モードでも、起こす、止める ID は 0x200 を足さない
TEST(DamiaoMotor, WakeAndDisableUseCommandIdInVelocityMode)
{
  const DamiaoMotor motor(Config(0x43, ControlMode::VELOCITY), DamiaoModel::DM2325);
  CanMotorFrame frame = DirtyFrame();
  motor.EncodeWakeUp(frame);
  EXPECT_EQ(frame.id, 0x43u);
  frame = DirtyFrame();
  EXPECT_TRUE(motor.EncodeDisable(frame));
  EXPECT_EQ(frame.id, 0x43u);
}

TEST(DamiaoMotor, DecodeMatchesCan)
{
  for (const ModelCase & m : MODELS) {
    const DamiaoMotor motor(Config(0x07, ControlMode::MIT), m.model);
    for (const uint16_t pos : {0, 32767, 65535}) {
      for (const uint16_t vel : {0, 2047, 4095}) {
        for (const uint16_t torque : {0, 2047, 4095}) {
          uint8_t data[8];
          PackDamiao(0x17, pos, vel, torque, data);
          MotorInfo expected = {};
          Can::ParseDMMotorFeedback(data, expected, m.pmax, m.vmax, m.tmax, m.gear_ratio);
          MotorState state;
          ASSERT_TRUE(motor.DecodeFeedback(data, state));
          EXPECT_EQ(state.position, expected.position_);
          EXPECT_EQ(state.velocity, expected.velocity_);
          EXPECT_EQ(state.effort, expected.torque_);
          EXPECT_EQ(state.temperature, 55.0f);
        }
      }
    }
  }
}

TEST(DamiaoMotor, SignAndZero)
{
  CanMotorConfig config = Config(0x02, ControlMode::MIT);
  config.sign = -1.0f;
  config.zero_offset = -0.2618f;
  const DamiaoMotor motor(config, DamiaoModel::DM3507);
  JointCommand command;
  command.position = 0.3f;
  command.velocity = 5.0f;
  command.torque = 1.0f;
  CanMotorFrame frame = DirtyFrame();
  ASSERT_TRUE(motor.EncodeCommand(command, frame));

  // 指令の値を、そのままフィードバックの並びに詰め替える
  const uint16_t pos = static_cast<uint16_t>((frame.data[0] << 8) | frame.data[1]);
  const uint16_t vel = static_cast<uint16_t>((frame.data[2] << 4) | (frame.data[3] >> 4));
  const uint16_t torque =
    static_cast<uint16_t>(((frame.data[6] & 0x0F) << 8) | frame.data[7]);
  uint8_t data[8];
  PackDamiao(0x12, pos, vel, torque, data);

  // モータから見た値。行きと帰りの両方で間違えると打ち消し合うので、途中も見る
  MotorInfo raw = {};
  Can::ParseDMMotorFeedback(
    data, raw, Can::DM3507_PMAX, Can::DM3507_VMAX, Can::DM3507_TMAX, 1.0f);
  EXPECT_NEAR(raw.position_, -0.5618f, 0.001f);
  EXPECT_NEAR(raw.velocity_, -5.0f, 0.03f);
  EXPECT_NEAR(raw.torque_, -1.0f, 0.003f);

  MotorState state;
  ASSERT_TRUE(motor.DecodeFeedback(data, state));
  EXPECT_NEAR(state.position, 0.3f, 0.001f);
  EXPECT_NEAR(state.velocity, 5.0f, 0.03f);
  EXPECT_NEAR(state.effort, 1.0f, 0.003f);
}

// 先頭バイトは「CAN ID の下位 8 bit | 状態 << 4」。ID が 16 以上だと、状態に ID が混ざる
TEST(DamiaoMotor, MasksCanIdFromError)
{
  struct
  {
    uint8_t head;
    uint8_t error;
    bool enabled;
    bool fault;
  } const cases[] = {
    {0x43, 0, false, false},
    {0x53, 1, true, false},
    {0xC3, 8, false, true},
    {0xD3, 9, false, true},
  };
  const DamiaoMotor motor(Config(0x43, ControlMode::VELOCITY), DamiaoModel::DM2325);
  for (const auto & c : cases) {
    uint8_t data[8];
    PackDamiao(c.head, 0, 0, 0, data);
    MotorState state;
    ASSERT_TRUE(motor.DecodeFeedback(data, state));
    EXPECT_EQ(state.error, c.error) << static_cast<int>(c.head);
    EXPECT_EQ(state.enabled, c.enabled) << static_cast<int>(c.head);
    EXPECT_EQ(state.fault, c.fault) << static_cast<int>(c.head);
  }
}

TEST(DamiaoMotor, RejectsTorqueMode)
{
  const DamiaoMotor motor(Config(0x07, ControlMode::TORQUE), DamiaoModel::DM4310);
  EXPECT_FALSE(motor.IsValid());
  CanMotorFrame frame = DirtyFrame();
  EXPECT_FALSE(motor.EncodeCommand(JointCommand(), frame));
  EXPECT_EQ(frame.id, 0xDEADu);
}

TEST(LkMotor, TorqueMatchesCan)
{
  struct
  {
    float torque;
    int16_t raw;
  } const cases[] = {{0.0f, 0}, {1.9f, 1}, {-1.9f, -1}, {800.0f, 800}, {-800.0f, -800}};
  const LkMotor motor(Config(0x141, ControlMode::TORQUE));
  for (const auto & c : cases) {
    JointCommand command;
    command.torque = c.torque;
    uint8_t expected[8];
    Can::PrepareLKMotorTorqueCmd(c.raw, expected);
    CanMotorFrame frame = DirtyFrame();
    ASSERT_TRUE(motor.EncodeCommand(command, frame));
    EXPECT_EQ(frame.id, 0x141u);
    EXPECT_TRUE(SameBytes(frame.data, expected)) << c.torque;
  }
}

TEST(LkMotor, DecodeMatchesCan)
{
  const LkMotor motor(Config(0x141, ControlMode::TORQUE));
  uint8_t data[8];
  PackLk(50000, data);
  MotorInfo expected = {};
  Can::ParseLKMotorFeedback(data, expected);
  MotorState state;
  ASSERT_TRUE(motor.DecodeFeedback(data, state));
  EXPECT_EQ(state.position, expected.position_);  // wrap_angle が無ければ畳まない（4.79 rad）
  EXPECT_EQ(state.velocity, expected.velocity_);
  EXPECT_EQ(state.effort, expected.current_);
  EXPECT_EQ(state.temperature, 40.0f);
  EXPECT_EQ(state.error, 0);
  EXPECT_TRUE(state.enabled);
  EXPECT_FALSE(state.fault);
}

TEST(LkMotor, DecodeWrapsAngle)
{
  CanMotorConfig config = Config(0x141, ControlMode::TORQUE);
  config.zero_offset = -1.856f;
  config.wrap_angle = true;
  const LkMotor motor(config);
  struct
  {
    uint16_t raw;
    float position;
  } const cases[] = {
    {0, -1.856f},
    {32768, PI - 1.856f},
    {52429, 1.6f * PI - 1.856f - 2.0f * PI},  // 畳まないと 3.17
    {65535, -1.856f},                         // 2π - 1.856 を畳む
  };
  for (const auto & c : cases) {
    uint8_t data[8];
    PackLk(c.raw, data);
    MotorState state;
    ASSERT_TRUE(motor.DecodeFeedback(data, state));
    EXPECT_NEAR(state.position, c.position, 0.0002f) << c.raw;
  }
}

TEST(LkMotor, WakeAndIdleReadState)
{
  const LkMotor motor(Config(0x141, ControlMode::TORQUE));
  uint8_t expected[8];
  Can::PrepareLKMotorReadMotorState2(expected);
  CanMotorFrame frame = DirtyFrame();
  motor.EncodeWakeUp(frame);
  EXPECT_EQ(frame.id, 0x141u);
  EXPECT_TRUE(SameBytes(frame.data, expected));
  frame = DirtyFrame();
  motor.EncodeIdle(frame);
  EXPECT_EQ(frame.id, 0x141u);
  EXPECT_TRUE(SameBytes(frame.data, expected));
}

TEST(LkMotor, DisableTurnsMotorOff)
{
  const LkMotor motor(Config(0x141, ControlMode::TORQUE));
  uint8_t expected[8];
  Can::PrepareLKMotorMotorOff(expected);
  CanMotorFrame frame = DirtyFrame();
  EXPECT_TRUE(motor.EncodeDisable(frame));
  EXPECT_EQ(frame.id, 0x141u);
  EXPECT_TRUE(SameBytes(frame.data, expected));
}

// 止める指令への返事を、角度 0 と読まない
TEST(LkMotor, IgnoresReplyToDisable)
{
  const LkMotor motor(Config(0x141, ControlMode::TORQUE));
  const uint8_t reply[8] = {0x80, 0, 0, 0, 0, 0, 0, 0};
  MotorState state;
  state.position = 1.5f;
  EXPECT_FALSE(motor.DecodeFeedback(reply, state));
  EXPECT_EQ(state.position, 1.5f);
}

// 範囲を超えた指令で、向きが逆にならない。数でない値は 0
TEST(LkMotor, LimitsTorqueToInt16)
{
  const LkMotor motor(Config(0x141, ControlMode::TORQUE));
  struct
  {
    float torque;
    int16_t raw;
  } const cases[] = {
    {40000.0f, 32767}, {-40000.0f, -32767}, {INFINITY, 0}, {-INFINITY, 0}, {NAN, 0}};
  for (const auto & c : cases) {
    JointCommand command;
    command.torque = c.torque;
    uint8_t expected[8];
    Can::PrepareLKMotorTorqueCmd(c.raw, expected);
    CanMotorFrame frame = DirtyFrame();
    ASSERT_TRUE(motor.EncodeCommand(command, frame));
    EXPECT_TRUE(SameBytes(frame.data, expected)) << c.torque;
  }
}

// 速度モードの指令は 0x200 を足した ID で送る。足しても 11 bit に収まること
TEST(DamiaoMotor, IsValidChecksVelocityId)
{
  const auto valid = [](uint32_t id, ControlMode mode) {
      CanMotorConfig config = Config(id, mode);
      config.feedback_id = 0x01;
      return DamiaoMotor(config, DamiaoModel::DM2325).IsValid();
    };
  EXPECT_TRUE(valid(0x56F, ControlMode::VELOCITY));
  EXPECT_FALSE(valid(0x600, ControlMode::VELOCITY));
  EXPECT_TRUE(valid(0x600, ControlMode::MIT));
  EXPECT_FALSE(valid(0x800, ControlMode::MIT));
}

// フィードバックの先頭バイトで ID と状態が重なり、イネーブル（1）か異常（8 以上）が読めなくなる ID は使えない
TEST(DamiaoMotor, IsValidRejectsIdThatHidesState)
{
  for (uint32_t id = 0; id < 0x200; ++id) {
    CanMotorConfig config = Config(id, ControlMode::MIT);
    config.feedback_id = 0x01;
    const DamiaoMotor motor(config, DamiaoModel::DM4310);
    bool readable = true;
    for (uint8_t code = 0; code < 16; ++code) {
      uint8_t data[8];
      PackDamiao(static_cast<uint8_t>((id & 0xFF) | (code << 4)), 0, 0, 0, data);
      MotorState state;
      ASSERT_TRUE(motor.DecodeFeedback(data, state));
      if (code == 1) {
        readable = readable && state.enabled;
      }
      if (code >= 8) {
        readable = readable && state.fault;
      }
    }
    EXPECT_EQ(motor.IsValid(), readable) << id;
  }
}

TEST(CanMotorBase, IsValidChecksConfig)
{
  const CanMotorConfig good = Config(0x141, ControlMode::TORQUE);
  EXPECT_TRUE(LkMotor(good).IsValid());
  EXPECT_EQ(LkMotor(good).GetConfig().feedback_id, good.feedback_id);

  CanMotorConfig config = good;
  config.sign = -1.0f;
  EXPECT_TRUE(LkMotor(config).IsValid());
  config.sign = 0.0f;
  EXPECT_FALSE(LkMotor(config).IsValid());
  config.sign = 2.0f;
  EXPECT_FALSE(LkMotor(config).IsValid());

  config = good;
  config.command_id = 0x7FF;
  config.feedback_id = 0x7FF;
  EXPECT_TRUE(LkMotor(config).IsValid());
  config.command_id = 0x800;
  EXPECT_FALSE(LkMotor(config).IsValid());
  config = good;
  config.feedback_id = 0x800;
  EXPECT_FALSE(LkMotor(config).IsValid());

  EXPECT_FALSE(LkMotor(Config(0x141, ControlMode::MIT)).IsValid());
  EXPECT_FALSE(LkMotor(Config(0x141, ControlMode::VELOCITY)).IsValid());
}

// メーカーも動かし方も違うモータを、1 つの表で同じように扱える
TEST(CanMotorBase, TableOfMixedMotors)
{
  const LkMotor yaw(Config(0x141, ControlMode::TORQUE));
  const DamiaoMotor pitch(Config(0x02, ControlMode::MIT), DamiaoModel::DM3507);
  std::vector<DamiaoMotor> wheels;
  std::vector<DamiaoMotor> legs;
  for (uint32_t i = 0; i < 4; ++i) {
    wheels.emplace_back(Config(0x43 + i, ControlMode::VELOCITY), DamiaoModel::DM2325);
    legs.emplace_back(Config(0x07 + i, ControlMode::MIT), DamiaoModel::DM4310);
  }
  std::vector<const CanMotorBase *> table = {&yaw, &pitch};
  for (uint32_t i = 0; i < 4; ++i) {
    table.push_back(&wheels[i]);
    table.push_back(&legs[i]);
  }
  ASSERT_EQ(table.size(), 10u);
  for (const CanMotorBase * motor : table) {
    EXPECT_TRUE(motor->IsValid());
    const uint32_t id = motor->GetConfig().command_id;
    const bool velocity = motor->GetConfig().mode == ControlMode::VELOCITY;
    CanMotorFrame frame = DirtyFrame();
    EXPECT_TRUE(motor->EncodeCommand(JointCommand(), frame));
    EXPECT_EQ(frame.id, velocity ? 0x200u + id : id);
    motor->EncodeWakeUp(frame);
    EXPECT_EQ(frame.id, id);
    const uint8_t data[8] = {};
    MotorState state;
    EXPECT_TRUE(motor->DecodeFeedback(data, state));
  }
}

TEST(CanMotorBase, NeedsWakeUp)
{
  const DamiaoMotor damiao(Config(0x07, ControlMode::MIT), DamiaoModel::DM4310);
  const LkMotor lk(Config(0x141, ControlMode::TORQUE));
  for (const uint32_t rx_count : {0u, 1u, 100u}) {
    for (const bool stale : {false, true}) {
      for (const bool tripped : {false, true}) {
        JointStatus status;
        status.rx_count = rx_count;
        status.stale = stale;
        status.tripped = tripped;
        EXPECT_EQ(damiao.NeedsWakeUp(status), !tripped);
        EXPECT_EQ(lk.NeedsWakeUp(status), !tripped && (rx_count == 0 || stale));
      }
    }
  }
}
}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
