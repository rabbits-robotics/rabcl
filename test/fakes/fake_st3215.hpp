// 偽の ST3215。レジスタを持ち、送られたバイト列に答え、ステップの指令ぶん動く
#ifndef FAKE_ST3215_HPP_
#define FAKE_ST3215_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "rabcl/component/st3215.hpp"

class FakeSt3215 : public rabcl::St3215Port
{
public:
  using Protocol = rabcl::St3215Protocol;

  static constexpr uint8_t ID = 1;
  static constexpr float START_POSITION = 1828.0f;  // [count] 起動したときの絶対角

  // 受け付けた書き込み。Move は reg が REG_ACC で、steps と speed が入る。ほかは value
  struct Record
  {
    uint8_t reg;
    uint8_t value;
    int16_t steps;
    uint16_t speed;
  };

  FakeSt3215()
  {
    regs_[Protocol::REG_MODE] = static_cast<uint8_t>(Protocol::Mode::STEP);
    regs_[Protocol::REG_LOCK] = 1;
    regs_[Protocol::REG_PRESENT_VOLTAGE] = 120;
    regs_[Protocol::REG_PRESENT_TEMPERATURE] = 30;
  }

  int Transfer(
    const uint8_t * tx, size_t tx_len, uint8_t * rx, size_t rx_len, uint32_t /*timeout_ms*/)
  override
  {
    ++transfers_;
    const std::vector<uint8_t> reply = OnPacket(std::vector<uint8_t>(tx, tx + tx_len));
    const size_t n = std::min(reply.size(), rx_len);
    std::copy_n(reply.begin(), n, rx);
    return static_cast<int>(n);
  }

  std::vector<uint8_t> OnPacket(const std::vector<uint8_t> & packet)
  {
    if (!responding_ || packet.size() < 6 || packet[2] != ID) {
      return {};
    }
    std::vector<uint8_t> data;
    if (packet[4] == Protocol::INST_PING) {
      ++pings_;
    } else if (packet[4] == Protocol::INST_READ) {
      UpdatePresent();
      data.assign(regs_ + packet[5], regs_ + packet[5] + packet[6]);
      status_reads_ += packet[5] == Protocol::REG_PRESENT_POSITION ? 1 : 0;
    } else if (packet[4] == Protocol::INST_WRITE) {
      if (packet[5] == Protocol::REG_ACC && drop_moves_ > 0) {
        --drop_moves_;
        return {};
      }
      Write(packet[5], packet.data() + 6, static_cast<uint8_t>(packet[3] - 3));
    }
    std::vector<uint8_t> reply = {0xFF, 0xFF, ID, static_cast<uint8_t>(data.size() + 2), error_};
    reply.insert(reply.end(), data.begin(), data.end());
    uint8_t sum = 0;
    for (size_t i = 2; i < reply.size(); ++i) {
      sum = static_cast<uint8_t>(sum + reply[i]);
    }
    reply.push_back(static_cast<uint8_t>(~sum));
    return reply;
  }

  // dt [s] だけ動かす
  void Advance(float dt)
  {
    if (!IsTorqueOn() || remaining_ == 0.0f) {
      return;
    }
    const float speed = Protocol::GetU16(regs_ + Protocol::REG_GOAL_SPEED);
    float move = std::clamp(remaining_, -speed * dt, speed * dt);
    if (jammed_ && move > 0.0f) {
      // 噛んだ所より先へは進めない
      move = std::clamp(jam_position_ - position_, 0.0f, move);
    }
    position_ += move;
    remaining_ -= move;
    if (jammed_ && releases_ && position_ < jam_position_ - JAM_RELEASE_COUNTS) {
      jammed_ = false;
    }
  }

  void SetResponding(bool responding) {responding_ = responding;}
  void DropMoves(int n) {drop_moves_ = n;}  // 次の n 回の Move を受け取らず、返事もしない
  void SetPosition(float position) {position_ = position;}
  // 正転の側に球が噛んだ。releases なら、1 セルの半分より多く戻ると外れる
  void Jam(bool releases = true)
  {
    jammed_ = true;
    releases_ = releases;
    jam_position_ = position_;
  }
  void SetOverload() {error_ = 0x20;}  // 過負荷保護。トルクを切ると消える
  void IgnoreStepMode(bool ignore) {ignore_step_mode_ = ignore;}  // ステップモードに戻れない故障

  bool IsJammed() const {return jammed_;}
  bool IsTorqueOn() const {return regs_[Protocol::REG_TORQUE_ENABLE] != 0;}
  uint8_t GetMode() const {return regs_[Protocol::REG_MODE];}
  float GetPosition() const {return position_;}  // [count] 回ったぶんの合計
  int GetPings() const {return pings_;}
  int GetStatusReads() const {return status_reads_;}
  int GetTransfers() const {return transfers_;}  // 返事をしなかったものも数える
  const std::vector<Record> & GetWrites() const {return writes_;}
  void ClearWrites() {writes_.clear();}

private:
  static constexpr float COUNTS_PER_TURN = 4096.0f;
  static constexpr float JAM_RELEASE_COUNTS = 85.0f;
  static constexpr int16_t IDLE_LOAD = 30;
  static constexpr int16_t JAM_LOAD = 1000;    // [0.1 %]
  static constexpr int16_t JAM_CURRENT = 500;  // [6.5 mA]
  static constexpr uint16_t LOAD_SIGN = 1u << 10;

  void Write(uint8_t reg, const uint8_t * data, uint8_t len)
  {
    if (reg == Protocol::REG_MODE && ignore_step_mode_ &&
      data[0] == static_cast<uint8_t>(Protocol::Mode::STEP))
    {
      return;
    }
    std::memcpy(regs_ + reg, data, len);
    Record record = {reg, data[0], 0, 0};
    if (reg == Protocol::REG_TORQUE_ENABLE) {
      remaining_ = 0.0f;
      if (data[0] == 0) {
        error_ = 0;
      }
    } else if (reg == Protocol::REG_ACC && len == 7) {
      record.steps = Protocol::DecodeSigned(Protocol::GetU16(regs_ + Protocol::REG_GOAL_POSITION));
      record.speed = Protocol::GetU16(regs_ + Protocol::REG_GOAL_SPEED);
      if (IsTorqueOn()) {
        remaining_ += record.steps;
      }
    }
    writes_.push_back(record);
  }

  void UpdatePresent()
  {
    const bool step = GetMode() == static_cast<uint8_t>(Protocol::Mode::STEP);
    const float absolute =
      std::fmod(std::fmod(position_, COUNTS_PER_TURN) + COUNTS_PER_TURN, COUNTS_PER_TURN);
    const auto present = static_cast<int16_t>(std::lround(step ? remaining_ : absolute));
    const bool stuck = jammed_ && remaining_ > 0.0f && position_ >= jam_position_;
    const bool moving = remaining_ != 0.0f;
    const int16_t load = stuck ? JAM_LOAD : (moving ? IDLE_LOAD : 0);
    const int16_t current = stuck ? JAM_CURRENT : (moving ? IDLE_LOAD : 0);
    Protocol::PutU16(Protocol::EncodeSigned(present), regs_ + Protocol::REG_PRESENT_POSITION);
    Protocol::PutU16(static_cast<uint16_t>(load | LOAD_SIGN), regs_ + Protocol::REG_PRESENT_LOAD);
    Protocol::PutU16(Protocol::EncodeSigned(current), regs_ + Protocol::REG_PRESENT_CURRENT);
    regs_[Protocol::REG_MOVING] = moving ? 1 : 0;
  }

  uint8_t regs_[128] = {};
  uint8_t error_ = 0;
  bool responding_ = true;
  bool ignore_step_mode_ = false;
  bool jammed_ = false;
  bool releases_ = true;
  int drop_moves_ = 0;
  int pings_ = 0;
  int status_reads_ = 0;
  int transfers_ = 0;
  float jam_position_ = 0.0f;
  float position_ = START_POSITION;
  float remaining_ = 0.0f;  // ステップモードで、目標までの残り
  std::vector<Record> writes_;
};

#endif  // FAKE_ST3215_HPP_
