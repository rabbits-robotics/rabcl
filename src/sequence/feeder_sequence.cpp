#include "rabcl/sequence/feeder_sequence.hpp"

namespace rabcl
{
FeederSequence::FeederSequence(St3215Port & port, const FeederSequenceConfig & config)
: config_(config), servo_(port, config.servo_id, config.response_timeout_ms),
  feeder_(config.feeder), recovery_(config.recovery)
{
}

bool FeederSequence::IsValid() const
{
  return config_.response_timeout_ms > 0 && config_.status_period_ms > 0 &&
         config_.connect_period_ms > 0 && config_.fail_limit > 0 &&
         config_.feeder.period_s > 0.0f && config_.feeder.counts_per_cell > 0.0f &&
         config_.recovery.counts_per_cell == config_.feeder.counts_per_cell &&
         config_.recovery.stall_reads > 0 && config_.recovery.retry_limit > 0 &&
         config_.recovery.timeout_s > 0.0f;
}

void FeederSequence::Step(Feeder::Mode mode, bool command_lost, int64_t now_us)
{
  if (!IsValid()) {
    return;
  }
  const int64_t now_ms = now_us / 1000;
  const float now_s = static_cast<float>(now_us) / 1e6f;
  if (command_lost) {
    feeder_.Cancel();
    mode = Feeder::Mode::STOP;
  }
  if (status_.state == FeederSequenceState::NOT_READY) {
    StepNotReady(now_ms, now_s);
  } else {
    StepReady(mode, now_ms, now_s);
  }
  UpdateStatus();
}

void FeederSequence::StepNotReady(int64_t now_ms, float now_s)
{
  if (connect_tried_ && now_ms - last_connect_ms_ < config_.connect_period_ms) {
    return;
  }
  connect_tried_ = true;
  last_connect_ms_ = now_ms;
  if (Connect(now_s)) {
    status_.state = FeederSequenceState::READY;
  }
}

bool FeederSequence::Connect(float now_s)
{
  if (!servo_.Ping()) {
    return false;
  }
  // 先にトルクを切る。過負荷保護を解除し、位置モードに切り替えたときに古い目標角へ飛ばない
  if (!servo_.SetTorque(false)) {
    return false;
  }
  uint8_t mode = 0xFF;
  if (!servo_.ReadU8(St3215Protocol::REG_MODE, mode)) {
    return false;
  }
  status_.mode = mode;
  // 絶対角は位置モードでしか読めない（ステップモードは目標までの残りを返す）。
  // 読んだらステップモードに戻す。戻せなければ、トルクは入れない
  if (!servo_.SetMode(St3215Protocol::Mode::POSITION)) {
    return false;
  }
  St3215Status servo;
  const bool read_ok = servo_.ReadStatus(servo);
  if (!servo_.SetMode(St3215Protocol::Mode::STEP) || !read_ok) {
    return false;
  }
  if (!servo_.SetTorque(true)) {
    return false;
  }
  // 詰まりのあとは、噛んだ球の方（前）へ進まず、後ろの穴に合わせる
  const int16_t align = jam_reconnect_ ?
    feeder_.AlignStepsBackward(servo.position, config_.phase_offset, config_.align_tolerance) :
    feeder_.AlignSteps(servo.position, config_.phase_offset);
  if (align != 0 && !servo_.Move(align, config_.recovery_speed, config_.acc)) {
    return false;
  }
  status_.align_position = servo.position;
  status_.align_steps = align;
  if (jam_reconnect_) {
    jam_reconnect_ = false;
    recovery_.ResumeAfterReconnect(now_s);
  } else {
    recovery_.Reset();
  }
  action_ = {};
  action_.block_forward = recovery_.GetState() == JamRecovery::State::JAMMED;
  pending_move_ = 0;
  return true;
}

void FeederSequence::StepReady(Feeder::Mode mode, int64_t now_ms, float now_s)
{
  bool failed = false;
  bool talked = false;
  // 読みと詰まりの判定を、新しい 1 セルより先にする。あとにすると、判定のあとに出した分が戻す量に入らない
  if (now_ms - last_read_ms_ >= config_.status_period_ms) {
    last_read_ms_ = now_ms;
    talked = true;
    St3215Status servo;
    status_.status_ok = servo_.ReadStatus(servo);
    failed = !status_.status_ok;
    if (status_.status_ok) {
      status_.servo = servo;
      if (Recover(servo, now_ms, now_s)) {
        return;
      }
    }
  }
  if (pending_move_ != 0) {
    talked = true;
    failed = !SendRecoveryMove(pending_move_) || failed;
  }
  // 出させない向きは STOP に置き換える（作ってから捨てると、Feeder の端数と数がずれる）
  if ((action_.block_forward && mode == Feeder::Mode::FORWARD) ||
    (action_.block_reverse && mode == Feeder::Mode::REVERSE))
  {
    mode = Feeder::Mode::STOP;
  }
  const int16_t steps = feeder_.Update(mode, now_s);
  if (steps < 0) {
    recovery_.NotifyReverse();  // 操作者の逆転が優先。JAMMED の解除と、復旧の中断
    action_.block_forward = false;
    pending_move_ = 0;
  }
  if (steps != 0) {
    talked = true;
    if (servo_.Move(steps, config_.step_speed, config_.acc)) {
      ++status_.moves;
    } else {
      ++status_.move_fail;
      failed = true;
    }
  }
  if (!talked) {
    return;  // 何も話していない Step は、失敗の数に入れない
  }
  consecutive_fail_ = failed ? consecutive_fail_ + 1 : 0;
  if (consecutive_fail_ >= config_.fail_limit) {
    Disconnect();
    last_connect_ms_ = now_ms;
  }
}

bool FeederSequence::Recover(const St3215Status & servo, int64_t now_ms, float now_s)
{
  action_ =
    recovery_.Observe(servo.position, servo.load, servo.current, servo_.GetLastError(), now_s);
  if (action_.move != 0) {
    SendRecoveryMove(action_.move);
  }
  if (!action_.reconnect) {
    return false;
  }
  servo_.SetTorque(false);  // 押し続けない。Connect でも切るので、結果は見ない
  Disconnect();
  pending_move_ = 0;
  jam_reconnect_ = true;
  last_connect_ms_ = now_ms - config_.connect_period_ms;  // 次の Step で接続する
  return true;
}

// 通らなければ pending_move_ に残す（送れないまま着いたと見なすと、その分の球が出ない）
bool FeederSequence::SendRecoveryMove(int16_t move)
{
  const bool ok = servo_.Move(move, config_.recovery_speed, config_.acc);
  if (ok) {
    ++status_.recovery_moves;
  } else {
    ++status_.move_fail;
  }
  pending_move_ = ok ? 0 : move;
  return ok;
}

void FeederSequence::Disconnect()
{
  status_.state = FeederSequenceState::NOT_READY;
  status_.status_ok = false;
  consecutive_fail_ = 0;
  feeder_.Cancel();  // 切れる前に押した分を、つながったあとに出さない
}

void FeederSequence::UpdateStatus()
{
  status_.cells = feeder_.GetCells();
  status_.sent_counts = feeder_.GetSentCounts();
  status_.timeouts = servo_.GetTimeouts();
  status_.last_error = servo_.GetLastError();
  status_.jam_state = recovery_.GetState();
  status_.jam_tries = recovery_.GetTries();
  status_.recoveries = recovery_.GetRecoveries();
  status_.jams = recovery_.GetJams();
}
}  // namespace rabcl
