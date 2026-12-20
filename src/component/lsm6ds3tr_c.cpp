#include "rabcl/component/lsm6ds3tr_c.hpp"

namespace rabcl
{

namespace
{

constexpr float DEG_TO_RAD = 3.14159265358979323846f / 180.0f;

struct RegisterValue
{
  uint8_t reg;
  uint8_t value;
};

// リセットのあとに書く設定。出力（CTRL1_XL、CTRL2_G）を最後に入れる
constexpr RegisterValue CONFIG_TABLE[] = {
  {LSM6DS3TRC::REG_CTRL3_C, LSM6DS3TRC::CTRL3_C_BDU_IF_INC},
  {LSM6DS3TRC::REG_CTRL4_C, LSM6DS3TRC::CTRL4_C_LPF1_SEL_G},
  {LSM6DS3TRC::REG_CTRL6_C, LSM6DS3TRC::CTRL6_C_FTYPE_315HZ},
  {LSM6DS3TRC::REG_CTRL1_XL, LSM6DS3TRC::CTRL1_XL_1K66_8G},
  {LSM6DS3TRC::REG_CTRL2_G, LSM6DS3TRC::CTRL2_G_1K66_2000DPS},
};
constexpr uint8_t CONFIG_COUNT = sizeof(CONFIG_TABLE) / sizeof(CONFIG_TABLE[0]);

int16_t ToInt16(uint8_t low, uint8_t high)
{
  return static_cast<int16_t>(static_cast<uint16_t>(low) | (static_cast<uint16_t>(high) << 8));
}

}  // namespace

void LSM6DS3TRC::Parse(const uint8_t raw[DATA_LEN], LSM6DS3TRCSample & out)
{
  for (int i = 0; i < 3; ++i) {
    out.gyro[i] = static_cast<float>(ToInt16(raw[2 * i],
        raw[2 * i + 1])) * GYRO_DPS_PER_LSB * DEG_TO_RAD;
    out.accel[i] =
      static_cast<float>(ToInt16(raw[6 + 2 * i],
        raw[7 + 2 * i])) * ACCEL_G_PER_LSB * STANDARD_GRAVITY;
  }
}

float LSM6DS3TRC::TemperatureC(const uint8_t raw[2])
{
  return static_cast<float>(ToInt16(raw[0], raw[1])) / TEMP_LSB_PER_DEG_C + TEMP_OFFSET_DEG_C;
}

LSM6DS3TRCDriver::LSM6DS3TRCDriver(LSM6DS3TRCBus & bus, const LSM6DS3TRCConfig & config)
: bus_(bus), config_(config)
{
}

bool LSM6DS3TRCDriver::Tick(uint32_t now_ms, LSM6DS3TRCSample & sample)
{
  // 待ちは、明けた回にそのまま次の操作をする。経過は符号なしの引き算で数える（now_ms が一周してもよい）
  if (state_ == State::WAIT_RETRY) {
    if (now_ms - mark_ms_ < config_.retry_ms) {
      return false;
    }
    state_ = State::CHECK_ID;
  }
  if (state_ == State::WAIT_RESET) {
    if (now_ms - mark_ms_ < config_.reset_wait_ms) {
      return false;
    }
    config_index_ = 0;
    state_ = State::CONFIGURE;
  }
  if (state_ == State::SETTLE && now_ms - mark_ms_ >= config_.settle_ms) {
    state_ = State::RUNNING;
  }

  switch (state_) {
    case State::CHECK_ID: {
        uint8_t who = 0;
        if (!bus_.Read(LSM6DS3TRC::REG_WHO_AM_I, &who, 1)) {
          ++error_count_;
          mark_ms_ = now_ms;
          state_ = State::WAIT_RETRY;
        } else if (who != LSM6DS3TRC::WHO_AM_I_VALUE) {
          mark_ms_ = now_ms;  // 合わない相手には、何も書かない
          state_ = State::WAIT_RETRY;
        } else {
          state_ = State::RESET;
        }
        return false;
      }
    case State::RESET:
      if (!bus_.Write(LSM6DS3TRC::REG_CTRL3_C, LSM6DS3TRC::CTRL3_C_SW_RESET)) {
        ++error_count_;
        Restart(now_ms, true);
      } else {
        mark_ms_ = now_ms;
        state_ = State::WAIT_RESET;
      }
      return false;
    case State::CONFIGURE:
      if (!bus_.Write(CONFIG_TABLE[config_index_].reg, CONFIG_TABLE[config_index_].value)) {
        ++error_count_;
        Restart(now_ms, true);
      } else if (++config_index_ >= CONFIG_COUNT) {
        consecutive_errors_ = 0;
        mark_ms_ = now_ms;
        state_ = State::SETTLE;
      }
      return false;
    case State::SETTLE: {
        LSM6DS3TRCSample discard = {};
        ReadSample(now_ms, discard);
        return false;
      }
    case State::RUNNING:
      return ReadSample(now_ms, sample);
    default:
      return false;
  }
}

// 12 バイトを読んで換算する。失敗を数え、続けて失敗した数が上限に達したら、初期化からやり直す
bool LSM6DS3TRCDriver::ReadSample(uint32_t now_ms, LSM6DS3TRCSample & sample)
{
  uint8_t raw[LSM6DS3TRC::DATA_LEN] = {};
  if (bus_.Read(LSM6DS3TRC::REG_OUTX_L_G, raw, LSM6DS3TRC::DATA_LEN)) {
    consecutive_errors_ = 0;
    LSM6DS3TRC::Parse(raw, sample);
    return true;
  }
  ++error_count_;
  if (++consecutive_errors_ >= config_.max_consecutive_errors) {
    Restart(now_ms, false);
  }
  return false;
}

// 手順 1 に戻る。wait が真なら retry_ms 待ってから、偽なら次の Tick で WHO_AM_I を読む
void LSM6DS3TRCDriver::Restart(uint32_t now_ms, bool wait)
{
  ++reinit_count_;
  consecutive_errors_ = 0;
  mark_ms_ = now_ms;
  state_ = wait ? State::WAIT_RETRY : State::CHECK_ID;
}

}  // namespace rabcl
