#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "fakes/fake_st3215.hpp"
#include "rabcl/sequence/feeder_sequence.hpp"

namespace rabcl
{
namespace
{
constexpr float CELL = 4096.0f / 8.0f / 3.0f;  // [count] 1 セル
constexpr float PHASE = 125.0f;
constexpr int64_t TICK_US = 10000;
constexpr uint16_t STEP_SPEED = 1750;
constexpr uint16_t RECOVERY_SPEED = 3000;
constexpr auto STOP = Feeder::Mode::STOP;
constexpr auto FORWARD = Feeder::Mode::FORWARD;
constexpr auto REVERSE = Feeder::Mode::REVERSE;

FeederSequenceConfig Config()
{
  FeederSequenceConfig config = {};
  config.servo_id = FakeSt3215::ID;
  config.response_timeout_ms = 10;
  config.feeder = {CELL, 0.1f};
  config.recovery = {CELL, 800, 308, 1, 2, 3, 1.0f, 20};
  config.phase_offset = PHASE;
  config.align_tolerance = 20.0f;
  config.step_speed = STEP_SPEED;
  config.recovery_speed = RECOVERY_SPEED;
  config.acc = 7;
  config.status_period_ms = 100;
  config.connect_period_ms = 1000;
  config.fail_limit = 5;
  return config;
}

class FeederSequenceTest : public testing::Test
{
protected:
  // 10 ms を ticks 回進める
  void Run(Feeder::Mode mode, int ticks, bool command_lost = false)
  {
    for (int i = 0; i < ticks; ++i) {
      sequence_.Step(mode, command_lost, now_us_);
      servo_.Advance(static_cast<float>(TICK_US) / 1e6f);
      now_us_ += TICK_US;
    }
  }

  // 接続し、位相合わせの動きが終わるまで
  void Connect()
  {
    Run(STOP, 20);
    ASSERT_EQ(Status().state, FeederSequenceState::READY);
    aligned_ = servo_.GetPosition();
  }

  // state になるまで進める。max_ticks で間に合わなければ失敗
  void RunUntil(FeederSequenceState state, Feeder::Mode mode, int max_ticks)
  {
    for (int i = 0; i < max_ticks && Status().state != state; ++i) {
      Run(mode, 1);
    }
    ASSERT_EQ(Status().state, state);
  }

  void RunUntilJam(JamRecovery::State state, Feeder::Mode mode, int max_ticks)
  {
    for (int i = 0; i < max_ticks && Status().jam_state != state; ++i) {
      Run(mode, 1);
    }
    ASSERT_EQ(Status().jam_state, state);
  }

  const FeederSequenceStatus & Status() const {return sequence_.GetStatus();}

  // 穴からのずれ [count]
  float HoleError() const
  {
    const float cells = (servo_.GetPosition() - PHASE) / CELL;
    return (cells - std::round(cells)) * CELL;
  }

  std::vector<FakeSt3215::Record> Moves() const
  {
    std::vector<FakeSt3215::Record> moves;
    for (const auto & w : servo_.GetWrites()) {
      if (w.reg == St3215Protocol::REG_ACC) {
        moves.push_back(w);
      }
    }
    return moves;
  }

  FakeSt3215 servo_;
  FeederSequence sequence_{servo_, Config()};
  int64_t now_us_ = 0;
  float aligned_ = 0.0f;
};

TEST_F(FeederSequenceTest, ConnectsAndAligns)
{
  EXPECT_EQ(Status().state, FeederSequenceState::NOT_READY);
  EXPECT_EQ(Status().mode, 0xFF);
  Run(STOP, 1);  // 時刻 0 でも、すぐ接続する
  ASSERT_EQ(Status().state, FeederSequenceState::READY);

  std::vector<FakeSt3215::Record> writes;
  for (const auto & w : servo_.GetWrites()) {
    if (w.reg != St3215Protocol::REG_LOCK) {
      writes.push_back(w);
    }
  }
  ASSERT_EQ(writes.size(), 5u);
  EXPECT_EQ(writes[0].reg, St3215Protocol::REG_TORQUE_ENABLE);
  EXPECT_EQ(writes[0].value, 0);
  EXPECT_EQ(writes[1].reg, St3215Protocol::REG_MODE);
  EXPECT_EQ(writes[1].value, static_cast<uint8_t>(St3215Protocol::Mode::POSITION));
  EXPECT_EQ(writes[2].reg, St3215Protocol::REG_MODE);
  EXPECT_EQ(writes[2].value, static_cast<uint8_t>(St3215Protocol::Mode::STEP));
  EXPECT_EQ(writes[3].reg, St3215Protocol::REG_TORQUE_ENABLE);
  EXPECT_EQ(writes[3].value, 1);
  EXPECT_EQ(writes[4].reg, St3215Protocol::REG_ACC);
  EXPECT_EQ(writes[4].value, 7);  // ACC
  EXPECT_EQ(writes[4].steps, 4);  // 1828 → 穴は 1831.67
  EXPECT_EQ(writes[4].speed, RECOVERY_SPEED);

  EXPECT_EQ(Status().mode, static_cast<uint8_t>(St3215Protocol::Mode::STEP));
  EXPECT_EQ(Status().align_position, 1828);
  EXPECT_EQ(Status().align_steps, 4);
  Run(STOP, 20);
  EXPECT_NEAR(HoleError(), 0.0f, 1.0f);
  EXPECT_EQ(Status().cells, 0);  // 位相合わせは装填に数えない
}

TEST_F(FeederSequenceTest, RetriesOncePerSecond)
{
  servo_.SetResponding(false);
  Run(STOP, 1);
  EXPECT_EQ(servo_.GetTransfers(), 1);
  Run(STOP, 99);  // 0.99 s まで
  EXPECT_EQ(servo_.GetTransfers(), 1);
  Run(STOP, 1);
  EXPECT_EQ(servo_.GetTransfers(), 2);
  EXPECT_EQ(Status().state, FeederSequenceState::NOT_READY);
  EXPECT_EQ(Status().timeouts, 2u);

  servo_.SetResponding(true);
  Run(STOP, 99);
  EXPECT_EQ(Status().state, FeederSequenceState::NOT_READY);
  Run(STOP, 1);
  EXPECT_EQ(Status().state, FeederSequenceState::READY);
}

// ステップモードに戻せないときに、トルクを入れない（古い目標角へ飛ぶ）
TEST_F(FeederSequenceTest, KeepsTorqueOffWhenStepModeFails)
{
  servo_.IgnoreStepMode(true);
  Run(FORWARD, 250);
  EXPECT_EQ(servo_.GetPings(), 3);
  EXPECT_EQ(Status().state, FeederSequenceState::NOT_READY);
  EXPECT_FALSE(servo_.IsTorqueOn());
  EXPECT_TRUE(Moves().empty());
}

TEST_F(FeederSequenceTest, NotReadyWhenAlignMoveFails)
{
  servo_.DropMoves(1);
  Run(STOP, 1);
  EXPECT_EQ(Status().state, FeederSequenceState::NOT_READY);
  Run(STOP, 100);
  EXPECT_EQ(Status().state, FeederSequenceState::READY);
}

TEST_F(FeederSequenceTest, DropsPressBeforeReady)
{
  servo_.SetResponding(false);
  Run(STOP, 10);
  Run(FORWARD, 5);
  Run(STOP, 5);
  servo_.SetResponding(true);
  RunUntil(FeederSequenceState::READY, STOP, 200);
  Run(STOP, 50);
  EXPECT_EQ(Status().cells, 0);
  EXPECT_EQ(Moves().size(), 1u);  // 位相合わせだけ
}

TEST_F(FeederSequenceTest, StepsAtPeriod)
{
  Connect();
  Run(FORWARD, 100);  // 1 s 押し続ける
  Run(STOP, 50);
  EXPECT_EQ(Status().cells, 10);
  EXPECT_EQ(Status().sent_counts, 1707);
  EXPECT_EQ(Status().moves, 10u);
  EXPECT_EQ(Status().move_fail, 0u);
  EXPECT_NEAR(servo_.GetPosition() - aligned_, 1707.0f, 0.5f);
  ASSERT_FALSE(Moves().empty());
  EXPECT_EQ(Moves().back().speed, STEP_SPEED);
  EXPECT_EQ(Moves().back().value, 7);
  EXPECT_EQ(Status().jam_state, JamRecovery::State::NORMAL);

  Run(REVERSE, 1);
  Run(STOP, 50);
  EXPECT_EQ(Status().cells, 9);
}

TEST_F(FeederSequenceTest, ReadsStatusAtPeriod)
{
  Connect();
  const int before = servo_.GetStatusReads();
  Run(STOP, 100);
  EXPECT_EQ(servo_.GetStatusReads() - before, 10);
  EXPECT_TRUE(Status().status_ok);
  EXPECT_EQ(Status().servo.voltage, 120);
  EXPECT_EQ(Status().servo.temperature, 30);
}

// 送りが追いつかないとき、残りが 2 セルを超えたら、同じ向きは出さない
TEST_F(FeederSequenceTest, LimitsQueueInBothDirections)
{
  for (const auto mode : {FORWARD, REVERSE}) {
    FakeSt3215 servo;
    FeederSequenceConfig config = Config();
    config.step_speed = 400;  // 1 セルに約 0.43 s
    FeederSequence sequence(servo, config);
    float farthest = 0.0f;
    for (int i = 0; i < 300; ++i) {
      sequence.Step(i < 20 ? STOP : mode, false, i * TICK_US);
      servo.Advance(static_cast<float>(TICK_US) / 1e6f);
      farthest = std::max(
        farthest, std::abs(
          static_cast<float>(sequence.GetStatus().sent_counts) -
          (servo.GetPosition() - FakeSt3215::START_POSITION - 4.0f)));
    }
    EXPECT_GT(farthest, 2.0f * CELL);
    EXPECT_LT(farthest, 3.5f * CELL);
  }
}

// 続けて 2 回叩いた 2 発目は、間隔が空くまで待つ。その間に途絶したら出さない
TEST_F(FeederSequenceTest, CancelsOnCommandLost)
{
  Connect();
  Run(FORWARD, 1);
  Run(STOP, 2);
  Run(FORWARD, 1);
  Run(STOP, 20);
  EXPECT_EQ(Status().cells, 2);  // 途絶が無ければ出る

  Run(FORWARD, 1);
  Run(STOP, 2);
  Run(FORWARD, 1);
  Run(STOP, 1, true);
  Run(STOP, 50);
  EXPECT_EQ(Status().cells, 3);
}

// 途絶中は、渡された mode が古いままでも送らない
TEST_F(FeederSequenceTest, IgnoresModeWhileCommandLost)
{
  Connect();
  Run(FORWARD, 50, true);
  EXPECT_EQ(Status().cells, 0);
  Run(FORWARD, 1);
  EXPECT_EQ(Status().cells, 1);
}

TEST_F(FeederSequenceTest, RecoversFromJam)
{
  Connect();
  servo_.ClearWrites();
  servo_.Jam();
  Run(FORWARD, 1);
  RunUntilJam(JamRecovery::State::BACKING, STOP, 20);
  RunUntilJam(JamRecovery::State::RETRYING, STOP, 50);
  EXPECT_FALSE(servo_.IsJammed());
  RunUntilJam(JamRecovery::State::NORMAL, STOP, 50);
  Run(STOP, 20);

  const auto moves = Moves();
  ASSERT_EQ(moves.size(), 3u);
  EXPECT_EQ(moves[0].steps, 171);
  EXPECT_LT(moves[1].steps, 0);
  EXPECT_EQ(moves[2].steps, -moves[1].steps);
  EXPECT_EQ(moves[1].speed, RECOVERY_SPEED);
  EXPECT_EQ(moves[2].speed, RECOVERY_SPEED);
  EXPECT_EQ(Status().recovery_moves, 2u);
  EXPECT_EQ(Status().moves, 1u);
  EXPECT_EQ(Status().recoveries, 1u);
  EXPECT_EQ(Status().jams, 0u);
  EXPECT_NEAR(servo_.GetPosition() - aligned_, 171.0f, 0.5f);
}

// 押し続けたまま詰まっても、送った数と動いた量が合う。復旧の間は新しい 1 セルを出さない
TEST_F(FeederSequenceTest, KeepsCountWhenJammedWhileHolding)
{
  Connect();
  Run(FORWARD, 25);
  servo_.Jam();
  RunUntilJam(JamRecovery::State::BACKING, FORWARD, 30);
  const int32_t cells = Status().cells;
  RunUntilJam(JamRecovery::State::RETRYING, FORWARD, 50);
  EXPECT_EQ(Status().cells, cells);
  RunUntilJam(JamRecovery::State::NORMAL, FORWARD, 50);
  Run(FORWARD, 50);
  EXPECT_GT(Status().cells, cells);
  Run(STOP, 100);
  EXPECT_NEAR(
    servo_.GetPosition() - aligned_, static_cast<float>(Status().sent_counts), 0.5f);
}

TEST_F(FeederSequenceTest, ResendsFailedRecoveryMove)
{
  Connect();
  servo_.Jam();
  Run(FORWARD, 1);
  servo_.DropMoves(1);
  RunUntilJam(JamRecovery::State::BACKING, STOP, 20);
  EXPECT_EQ(Status().recovery_moves, 1u);  // 同じ Step の中で、すぐ送り直す
  EXPECT_EQ(Status().move_fail, 1u);
  Run(STOP, 100);
  EXPECT_EQ(Status().recovery_moves, 2u);
  EXPECT_EQ(Status().recoveries, 1u);
  EXPECT_NEAR(servo_.GetPosition() - aligned_, 171.0f, 0.5f);
}

// 送り直しは通るまで続く。次の Step でも送る
TEST_F(FeederSequenceTest, KeepsResendingRecoveryMove)
{
  Connect();
  servo_.Jam();
  Run(FORWARD, 1);
  servo_.DropMoves(3);
  RunUntilJam(JamRecovery::State::BACKING, STOP, 20);
  EXPECT_EQ(Status().move_fail, 2u);
  Run(STOP, 1);
  EXPECT_EQ(Status().move_fail, 3u);
  EXPECT_EQ(Status().recovery_moves, 0u);
  Run(STOP, 1);
  EXPECT_EQ(Status().recovery_moves, 1u);
  Run(STOP, 100);
  EXPECT_EQ(Status().recoveries, 1u);
}

// 操作者の逆転が優先。まだ通っていない復旧の Move は捨てる
TEST_F(FeederSequenceTest, ReverseCancelsRecovery)
{
  Connect();
  servo_.Jam();
  Run(FORWARD, 1);
  servo_.DropMoves(3);
  RunUntilJam(JamRecovery::State::BACKING, STOP, 20);
  Run(REVERSE, 1);
  EXPECT_EQ(Status().jam_state, JamRecovery::State::NORMAL);
  Run(STOP, 100);
  EXPECT_EQ(Status().recovery_moves, 0u);
  EXPECT_NEAR(servo_.GetPosition() - aligned_, 0.0f, 0.5f);  // 1 つ進めて 1 つ戻した
}

TEST_F(FeederSequenceTest, ReconnectsBackwardAfterOverload)
{
  Connect();
  servo_.SetPosition(PHASE + 10.0f * CELL + 120.0f);  // 近いのは前の穴（50 先）
  servo_.SetOverload();
  RunUntil(FeederSequenceState::NOT_READY, STOP, 20);
  EXPECT_FALSE(servo_.IsTorqueOn());
  EXPECT_FALSE(Status().status_ok);
  Run(STOP, 1);  // 1 s 待たずに、次の Step で接続する
  ASSERT_EQ(Status().state, FeederSequenceState::READY);
  EXPECT_EQ(Status().align_steps, -120);
  EXPECT_EQ(Status().jam_state, JamRecovery::State::NORMAL);
  EXPECT_EQ(Status().jam_tries, 1);
  Run(STOP, 20);
  EXPECT_NEAR(HoleError(), 0.0f, 1.0f);
}

// 前の穴のすぐ手前（許容の中）なら、戻らずにそこへ合わせる
TEST_F(FeederSequenceTest, AlignsForwardWithinTolerance)
{
  Connect();
  servo_.SetPosition(PHASE + 11.0f * CELL - 10.0f);
  servo_.SetOverload();
  RunUntil(FeederSequenceState::NOT_READY, STOP, 20);
  Run(STOP, 1);
  ASSERT_EQ(Status().state, FeederSequenceState::READY);
  EXPECT_EQ(Status().align_steps, 10);
}

// 過負荷が続いて 3 回目の再接続で、あきらめる。次の読みを待たずに、正転を出さない
TEST_F(FeederSequenceTest, JammedAfterRepeatedOverload)
{
  Connect();
  for (int i = 0; i < 3; ++i) {
    servo_.SetOverload();
    RunUntil(FeederSequenceState::NOT_READY, STOP, 20);
    RunUntil(FeederSequenceState::READY, STOP, 2);
  }
  EXPECT_EQ(Status().jam_state, JamRecovery::State::JAMMED);
  EXPECT_EQ(Status().jams, 1u);
  Run(FORWARD, 50);
  EXPECT_EQ(Status().cells, 0);
}

TEST_F(FeederSequenceTest, JammedClearsByReverse)
{
  Connect();
  servo_.Jam(false);  // 戻しても外れない
  Run(FORWARD, 1);
  RunUntilJam(JamRecovery::State::JAMMED, STOP, 200);
  EXPECT_EQ(Status().jam_tries, 3);
  Run(STOP, 50);
  Run(FORWARD, 50);
  EXPECT_EQ(Status().jam_state, JamRecovery::State::JAMMED);
  EXPECT_EQ(Status().cells, 1);  // 正転は出ない

  Run(REVERSE, 1);
  EXPECT_EQ(Status().jam_state, JamRecovery::State::NORMAL);
  EXPECT_EQ(Status().jam_tries, 0);
  EXPECT_EQ(Status().cells, 0);
}

// 話さなかった Step は数えない。状態の読みが 5 回続けて落ちたら、接続からやり直す
TEST_F(FeederSequenceTest, DisconnectsAfterConsecutiveFailures)
{
  Connect();
  servo_.SetResponding(false);
  Run(STOP, 40);  // 4 回落ちた
  EXPECT_EQ(Status().state, FeederSequenceState::READY);
  EXPECT_FALSE(Status().status_ok);
  EXPECT_EQ(Status().servo.voltage, 120);  // 最後に読めた値は残す
  servo_.SetResponding(true);
  Run(STOP, 10);
  servo_.SetResponding(false);
  Run(STOP, 40);
  EXPECT_EQ(Status().state, FeederSequenceState::READY);  // 1 回通ったので、数え直し
  RunUntil(FeederSequenceState::NOT_READY, STOP, 10);

  // 通信が切れただけなら、近い穴へ合わせ、詰まりの試行に数えない
  servo_.SetPosition(PHASE + 10.0f * CELL + 120.0f);
  servo_.SetResponding(true);
  const int pings = servo_.GetPings();
  Run(STOP, 99);
  EXPECT_EQ(servo_.GetPings(), pings);  // 切れてから 1 s 待つ
  Run(STOP, 1);
  EXPECT_EQ(Status().state, FeederSequenceState::READY);
  EXPECT_EQ(Status().align_steps, 50);
  EXPECT_EQ(Status().jam_tries, 0);

  // つながり直したら、失敗の数も 0 から
  servo_.SetResponding(false);
  Run(STOP, 20);
  EXPECT_FALSE(Status().status_ok);
  EXPECT_EQ(Status().state, FeederSequenceState::READY);
}

// 状態は読めても、復旧の Move が続けて通らないなら、接続からやり直す
TEST_F(FeederSequenceTest, DisconnectsWhenRecoveryMoveKeepsFailing)
{
  Connect();
  servo_.Jam();
  Run(FORWARD, 1);
  servo_.DropMoves(100);
  RunUntilJam(JamRecovery::State::BACKING, STOP, 20);
  Run(STOP, 3);
  EXPECT_EQ(Status().state, FeederSequenceState::READY);
  Run(STOP, 1);
  EXPECT_EQ(Status().state, FeederSequenceState::NOT_READY);
}

// つなぎ直したら、通らなかった復旧の Move は忘れる（進め直しの分が残っていると、余分に球が出る）
TEST_F(FeederSequenceTest, DropsRecoveryMoveOnReconnect)
{
  Connect();
  servo_.Jam();
  Run(FORWARD, 1);
  RunUntilJam(JamRecovery::State::BACKING, STOP, 20);
  servo_.DropMoves(1000);
  RunUntilJam(JamRecovery::State::RETRYING, STOP, 50);
  RunUntil(FeederSequenceState::NOT_READY, STOP, 10);
  servo_.DropMoves(0);
  RunUntil(FeederSequenceState::READY, STOP, 101);
  servo_.ClearWrites();
  Run(STOP, 100);
  EXPECT_TRUE(Moves().empty());
}

TEST(FeederSequence, IsValidChecksConfig)
{
  const auto valid = [](void (* change)(FeederSequenceConfig &)) {
      FakeSt3215 servo;
      FeederSequenceConfig config = Config();
      change(config);
      return FeederSequence(servo, config).IsValid();
    };
  EXPECT_TRUE(valid([](FeederSequenceConfig &) {}));
  EXPECT_FALSE(valid([](FeederSequenceConfig & c) {c.response_timeout_ms = 0;}));
  EXPECT_FALSE(valid([](FeederSequenceConfig & c) {c.status_period_ms = 0;}));
  EXPECT_FALSE(valid([](FeederSequenceConfig & c) {c.connect_period_ms = 0;}));
  EXPECT_FALSE(valid([](FeederSequenceConfig & c) {c.fail_limit = 0;}));
  EXPECT_FALSE(valid([](FeederSequenceConfig & c) {c.feeder.period_s = 0.0f;}));
  EXPECT_FALSE(
    valid(
      [](FeederSequenceConfig & c) {
        c.feeder.counts_per_cell = 0.0f;
        c.recovery.counts_per_cell = 0.0f;
      }));
  EXPECT_FALSE(valid([](FeederSequenceConfig & c) {c.recovery.counts_per_cell = 100.0f;}));
  EXPECT_FALSE(valid([](FeederSequenceConfig & c) {c.recovery.stall_reads = 0;}));
  EXPECT_FALSE(valid([](FeederSequenceConfig & c) {c.recovery.retry_limit = 0;}));
  EXPECT_FALSE(valid([](FeederSequenceConfig & c) {c.recovery.timeout_s = 0.0f;}));
}

// 設定が使えないなら、サーボに触らない（つなぎ直しを繰り返して、EEPROM に書き続けない）
TEST(FeederSequence, DoesNothingWithInvalidConfig)
{
  FakeSt3215 servo;
  FeederSequenceConfig config = Config();
  config.fail_limit = 0;
  FeederSequence sequence(servo, config);
  for (int i = 0; i < 300; ++i) {
    sequence.Step(FORWARD, false, i * TICK_US);
  }
  EXPECT_EQ(servo.GetTransfers(), 0);
  EXPECT_EQ(sequence.GetStatus().state, FeederSequenceState::NOT_READY);
}

// 詰まりで 1 度つなぎ直したあとに通信が切れたときは、詰まりとして扱わない
TEST_F(FeederSequenceTest, ForgetsJamAfterReconnect)
{
  Connect();
  servo_.SetOverload();
  RunUntil(FeederSequenceState::NOT_READY, STOP, 20);
  RunUntil(FeederSequenceState::READY, STOP, 2);
  servo_.SetResponding(false);
  RunUntil(FeederSequenceState::NOT_READY, STOP, 100);
  servo_.SetPosition(PHASE + 10.0f * CELL + 120.0f);
  servo_.SetResponding(true);
  RunUntil(FeederSequenceState::READY, STOP, 101);
  EXPECT_EQ(Status().align_steps, 50);
  EXPECT_EQ(Status().jam_tries, 0);
}

// 間隔を待っている 1 セルがあるときに、つなぎ直しになったら、その 1 セルは出さない
TEST_F(FeederSequenceTest, DropsPendingPressOnReconnect)
{
  Connect();
  Run(STOP, 5);
  Run(FORWARD, 1);
  Run(STOP, 2);
  Run(FORWARD, 1);
  servo_.SetOverload();
  RunUntil(FeederSequenceState::NOT_READY, STOP, 5);
  Run(STOP, 50);
  EXPECT_EQ(Status().state, FeederSequenceState::READY);
  EXPECT_EQ(Status().cells, 1);
}

// 押したまま応答が無くなり、戻ったときに、溜まった分を出さない
TEST_F(FeederSequenceTest, NoBurstAfterServoReturns)
{
  Connect();
  Run(FORWARD, 10);
  servo_.SetResponding(false);
  Run(FORWARD, 300);  // 3 s
  EXPECT_EQ(Status().state, FeederSequenceState::NOT_READY);
  servo_.SetResponding(true);
  RunUntil(FeederSequenceState::READY, FORWARD, 101);
  servo_.ClearWrites();
  const float before = servo_.GetPosition();
  Run(FORWARD, 50);  // 0.5 s
  EXPECT_EQ(Moves().size(), 5u);  // 0.1 s に 1 セルずつ
  for (const auto & move : Moves()) {
    EXPECT_LE(move.steps, 171);
  }
  Run(STOP, 50);
  EXPECT_NEAR(servo_.GetPosition() - before, 5.0f * CELL, CELL / 2.0f);
  EXPECT_NEAR(HoleError(), 0.0f, 2.0f);
}

// 応答が無いまま放して、切れる直前にもう 1 回叩く。つながり直したあとは、放したままなら 1 つも出さない
TEST(FeederSequence, NoStepAfterReturnWhenReleased)
{
  int pressed_just_before = 0;
  for (int hold = 0; hold < 60; ++hold) {
    for (int gap = 1; gap < 10; ++gap) {
      FakeSt3215 servo;
      FeederSequence sequence(servo, Config());
      int64_t now_us = 0;
      const auto run = [&](Feeder::Mode mode, int ticks) {
          for (int i = 0; i < ticks; ++i) {
            sequence.Step(mode, false, now_us);
            servo.Advance(static_cast<float>(TICK_US) / 1e6f);
            now_us += TICK_US;
          }
        };
      run(STOP, 25);  // 送りと状態の読みが、同じ Step に重ならないようにずらす
      ASSERT_EQ(sequence.GetStatus().state, FeederSequenceState::READY);
      run(FORWARD, 1);
      servo.SetResponding(false);
      run(FORWARD, hold);
      run(STOP, gap);
      const int32_t cells = sequence.GetStatus().cells;
      const bool connected = sequence.GetStatus().state == FeederSequenceState::READY;
      run(FORWARD, 1);
      const bool waiting = sequence.GetStatus().cells == cells;
      run(STOP, 10);
      pressed_just_before += connected && waiting && sequence.GetStatus().cells == cells ? 1 : 0;
      run(STOP, 90);
      ASSERT_EQ(sequence.GetStatus().state, FeederSequenceState::NOT_READY);
      servo.SetResponding(true);
      const int32_t cells_before_return = sequence.GetStatus().cells;
      run(STOP, 200);
      ASSERT_EQ(sequence.GetStatus().state, FeederSequenceState::READY);
      const int32_t added = sequence.GetStatus().cells - cells_before_return;
      EXPECT_EQ(added, 0) << "hold " << hold << " gap " << gap;
    }
  }
  EXPECT_GT(pressed_just_before, 0);  // 出す前に切れた場合を、本当に通っている
}
}  // namespace
}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
