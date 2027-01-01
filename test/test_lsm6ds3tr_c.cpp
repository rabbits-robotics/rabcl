#include <gtest/gtest.h>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#include "rabcl/component/lsm6ds3tr_c.hpp"

namespace rabcl
{

namespace
{

constexpr float DEG_TO_RAD = 3.14159265358979f / 180.0f;
constexpr float G = 9.80665f;

struct Op
{
  bool write;
  uint8_t reg;
  uint8_t value;  // 書きの値。読みでは 0
  uint8_t len;    // 読みの長さ。書きでは 0
  uint32_t t;     // 操作があった Tick の now_ms
};

class FakeBus : public LSM6DS3TRCBus
{
public:
  bool Read(uint8_t reg, uint8_t * out, uint8_t len) override
  {
    ops.push_back({false, reg, 0, len, now});
    if (reg == LSM6DS3TRC::REG_WHO_AM_I) {
      if (fail_id_reads > 0) {
        --fail_id_reads;
        return false;
      }
      out[0] = who;
      return true;
    }
    if (fail_data_reads > 0) {
      --fail_data_reads;
      return false;
    }
    std::memcpy(out, data, len <= sizeof(data) ? len : sizeof(data));
    return true;
  }

  bool Write(uint8_t reg, uint8_t value) override
  {
    ops.push_back({true, reg, value, 0, now});
    if (reg == fail_write_reg && fail_writes > 0) {
      --fail_writes;
      return false;
    }
    return true;
  }

  size_t WriteCount() const
  {
    size_t n = 0;
    for (const Op & op : ops) {
      n += op.write ? 1 : 0;
    }
    return n;
  }

  uint32_t now = 0;
  uint8_t who = LSM6DS3TRC::WHO_AM_I_VALUE;
  uint8_t data[12] = {0x01, 0x00, 0xFF, 0xFF, 0x00, 0x80, 0x00, 0x10, 0x00, 0xF0, 0xFF, 0x7F};
  int fail_id_reads = 0;
  int fail_data_reads = 0;
  uint8_t fail_write_reg = 0;
  int fail_writes = 0;
  std::vector<Op> ops;
};

LSM6DS3TRCConfig TestConfig()
{
  LSM6DS3TRCConfig config;
  config.reset_wait_ms = 10;
  config.settle_ms = 20;
  config.retry_ms = 50;
  config.max_consecutive_errors = 5;
  return config;
}

// 1 ms ごとに Tick を呼ぶ。true が返るまでの回数を返す（上限つき）。途中で 1 回の Tick の操作が 2 つ以上なら失敗にする
int TickUntilSample(
  LSM6DS3TRCDriver & driver, FakeBus & bus, LSM6DS3TRCSample & sample,
  int limit = 1000)
{
  for (int i = 0; i < limit; ++i) {
    const size_t before = bus.ops.size();
    const bool got = driver.Tick(bus.now, sample);
    EXPECT_LE(bus.ops.size() - before, 1u) << "tick " << i;
    ++bus.now;
    if (got) {
      return i + 1;
    }
  }
  return -1;
}

void ExpectWrite(const Op & op, uint8_t reg, uint8_t value)
{
  EXPECT_TRUE(op.write);
  EXPECT_EQ(op.reg, reg);
  EXPECT_EQ(op.value, value);
}

void ExpectRead(const Op & op, uint8_t reg, uint8_t len)
{
  EXPECT_FALSE(op.write);
  EXPECT_EQ(op.reg, reg);
  EXPECT_EQ(op.len, len);
}

}  // namespace

TEST(LSM6DS3TRCParse, LittleEndianSigned)
{
  const uint8_t raw[12] = {0x01, 0x00, 0xFF, 0xFF, 0x00, 0x80, 0x00, 0x10, 0x00, 0xF0, 0xFF, 0x7F};
  LSM6DS3TRCSample s = {};
  LSM6DS3TRC::Parse(raw, s);
  const float gyro_lsb = 0.070f * DEG_TO_RAD;
  const float accel_lsb = 0.000244f * G;
  EXPECT_NEAR(s.gyro[0], 1.0f * gyro_lsb, 1e-8f);
  EXPECT_NEAR(s.gyro[1], -1.0f * gyro_lsb, 1e-8f);
  EXPECT_NEAR(s.gyro[2], -32768.0f * gyro_lsb, 32768.0f * gyro_lsb * 1e-5f);
  EXPECT_NEAR(s.accel[0], 4096.0f * accel_lsb, 4096.0f * accel_lsb * 1e-5f);
  EXPECT_NEAR(s.accel[1], -4096.0f * accel_lsb, 4096.0f * accel_lsb * 1e-5f);
  EXPECT_NEAR(s.accel[2], 32767.0f * accel_lsb, 32767.0f * accel_lsb * 1e-5f);
}

TEST(LSM6DS3TRCTemperatureC, Scale)
{
  const uint8_t zero[2] = {0x00, 0x00};
  const uint8_t plus[2] = {0x00, 0x01};
  const uint8_t minus[2] = {0x00, 0xFF};
  EXPECT_FLOAT_EQ(LSM6DS3TRC::TemperatureC(zero), 25.0f);
  EXPECT_FLOAT_EQ(LSM6DS3TRC::TemperatureC(plus), 26.0f);
  EXPECT_FLOAT_EQ(LSM6DS3TRC::TemperatureC(minus), 24.0f);
}

TEST(LSM6DS3TRCDriver, InitSequence)
{
  FakeBus bus;
  LSM6DS3TRCDriver driver(bus, TestConfig());
  LSM6DS3TRCSample s = {};
  ASSERT_GT(TickUntilSample(driver, bus, s), 0);

  ASSERT_GE(bus.ops.size(), 8u);
  ExpectRead(bus.ops[0], 0x0F, 1);
  ExpectWrite(bus.ops[1], 0x12, 0x01);
  ExpectWrite(bus.ops[2], 0x12, 0x44);
  ExpectWrite(bus.ops[3], 0x13, 0x02);
  ExpectWrite(bus.ops[4], 0x15, 0x00);
  ExpectWrite(bus.ops[5], 0x10, 0x8C);
  ExpectWrite(bus.ops[6], 0x11, 0x8C);
  for (size_t i = 7; i < bus.ops.size(); ++i) {
    ExpectRead(bus.ops[i], 0x22, 12);
  }
  // リセットから設定の最初の書き込みまで、reset_wait_ms 以上あく
  EXPECT_GE(bus.ops[2].t - bus.ops[1].t, 10u);
  EXPECT_EQ(bus.WriteCount(), 6u);
}

TEST(LSM6DS3TRCDriver, SettleThenRunning)
{
  FakeBus bus;
  LSM6DS3TRCDriver driver(bus, TestConfig());
  LSM6DS3TRCSample s = {};
  EXPECT_FALSE(driver.IsRunning());
  ASSERT_GT(TickUntilSample(driver, bus, s), 0);
  EXPECT_TRUE(driver.IsRunning());

  // 設定の最後の書き込みから settle_ms たつまでは、true を返さない
  const uint32_t last_config_t = bus.ops[6].t;
  const uint32_t first_sample_t = bus.ops.back().t;
  EXPECT_GE(first_sample_t - last_config_t, 20u);
  EXPECT_LE(first_sample_t - last_config_t, 21u);

  LSM6DS3TRCSample expected = {};
  LSM6DS3TRC::Parse(bus.data, expected);
  for (int i = 0; i < 3; ++i) {
    EXPECT_FLOAT_EQ(s.gyro[i], expected.gyro[i]);
    EXPECT_FLOAT_EQ(s.accel[i], expected.accel[i]);
  }

  // そのあとは、Tick のたびに 12 バイトを 1 回読んで true を返す
  const size_t before = bus.ops.size();
  EXPECT_TRUE(driver.Tick(bus.now++, s));
  ASSERT_EQ(bus.ops.size(), before + 1);
  ExpectRead(bus.ops.back(), 0x22, 12);
  EXPECT_EQ(driver.GetErrorCount(), 0u);
  EXPECT_EQ(driver.GetReinitCount(), 0u);
}

TEST(LSM6DS3TRCDriver, WrongIdWritesNothing)
{
  FakeBus bus;
  bus.who = 0x69;
  LSM6DS3TRCDriver driver(bus, TestConfig());
  LSM6DS3TRCSample s = {};
  EXPECT_EQ(TickUntilSample(driver, bus, s, 200), -1);
  EXPECT_EQ(bus.WriteCount(), 0u);
  EXPECT_FALSE(driver.IsRunning());
  EXPECT_EQ(driver.GetErrorCount(), 0u);
  // retry_ms ごとに読み直す（200 ms で 0, 50, 100, 150 の 4 回）
  ASSERT_EQ(bus.ops.size(), 4u);
  for (size_t i = 0; i < bus.ops.size(); ++i) {
    ExpectRead(bus.ops[i], 0x0F, 1);
    EXPECT_EQ(bus.ops[i].t, 50u * i);
  }

  // 正しい相手になったら、走り出す
  bus.who = LSM6DS3TRC::WHO_AM_I_VALUE;
  EXPECT_GT(TickUntilSample(driver, bus, s), 0);
  EXPECT_TRUE(driver.IsRunning());
}

TEST(LSM6DS3TRCDriver, IdReadFailureRetries)
{
  FakeBus bus;
  bus.fail_id_reads = 1;
  LSM6DS3TRCDriver driver(bus, TestConfig());
  LSM6DS3TRCSample s = {};
  ASSERT_GT(TickUntilSample(driver, bus, s), 0);
  EXPECT_EQ(driver.GetErrorCount(), 1u);
  EXPECT_EQ(driver.GetReinitCount(), 0u);
  ExpectRead(bus.ops[0], 0x0F, 1);
  ExpectRead(bus.ops[1], 0x0F, 1);
  EXPECT_EQ(bus.ops[1].t - bus.ops[0].t, 50u);
}

TEST(LSM6DS3TRCDriver, ConfigWriteFailureRestarts)
{
  FakeBus bus;
  bus.fail_write_reg = 0x13;
  bus.fail_writes = 1;
  LSM6DS3TRCDriver driver(bus, TestConfig());
  LSM6DS3TRCSample s = {};
  ASSERT_GT(TickUntilSample(driver, bus, s), 0);
  EXPECT_TRUE(driver.IsRunning());
  EXPECT_EQ(driver.GetErrorCount(), 1u);
  EXPECT_EQ(driver.GetReinitCount(), 1u);

  // 読み 0x0F、リセット、0x44、0x13（失敗）のあと、retry_ms あけて 0x0F から始め直す
  ASSERT_GE(bus.ops.size(), 12u);
  ExpectWrite(bus.ops[3], 0x13, 0x02);
  ExpectRead(bus.ops[4], 0x0F, 1);
  EXPECT_EQ(bus.ops[4].t - bus.ops[3].t, 50u);
  ExpectWrite(bus.ops[5], 0x12, 0x01);
  ExpectWrite(bus.ops[6], 0x12, 0x44);
  ExpectWrite(bus.ops[7], 0x13, 0x02);
  ExpectWrite(bus.ops[8], 0x15, 0x00);
  ExpectWrite(bus.ops[9], 0x10, 0x8C);
  ExpectWrite(bus.ops[10], 0x11, 0x8C);
}

TEST(LSM6DS3TRCDriver, ReinitAfterConsecutiveErrors)
{
  FakeBus bus;
  LSM6DS3TRCDriver driver(bus, TestConfig());
  LSM6DS3TRCSample s = {};
  ASSERT_GT(TickUntilSample(driver, bus, s), 0);

  bus.fail_data_reads = 5;
  for (int i = 0; i < 4; ++i) {
    EXPECT_FALSE(driver.Tick(bus.now++, s));
    EXPECT_TRUE(driver.IsRunning()) << "failure " << i;
  }
  EXPECT_FALSE(driver.Tick(bus.now++, s));
  EXPECT_FALSE(driver.IsRunning());
  EXPECT_EQ(driver.GetErrorCount(), 5u);
  EXPECT_EQ(driver.GetReinitCount(), 1u);

  // 次の Tick で、WHO_AM_I から始め直す
  EXPECT_FALSE(driver.Tick(bus.now++, s));
  ExpectRead(bus.ops.back(), 0x0F, 1);

  ASSERT_GT(TickUntilSample(driver, bus, s), 0);
  EXPECT_TRUE(driver.IsRunning());
  EXPECT_EQ(driver.GetReinitCount(), 1u);
}

TEST(LSM6DS3TRCDriver, SuccessResetsConsecutiveCount)
{
  FakeBus bus;
  LSM6DS3TRCDriver driver(bus, TestConfig());
  LSM6DS3TRCSample s = {};
  ASSERT_GT(TickUntilSample(driver, bus, s), 0);

  bus.fail_data_reads = 4;
  for (int i = 0; i < 4; ++i) {
    EXPECT_FALSE(driver.Tick(bus.now++, s));
  }
  EXPECT_TRUE(driver.Tick(bus.now++, s));
  bus.fail_data_reads = 4;
  for (int i = 0; i < 4; ++i) {
    EXPECT_FALSE(driver.Tick(bus.now++, s));
  }
  EXPECT_TRUE(driver.IsRunning());
  EXPECT_TRUE(driver.Tick(bus.now++, s));
  EXPECT_EQ(driver.GetErrorCount(), 8u);
  EXPECT_EQ(driver.GetReinitCount(), 0u);
}

TEST(LSM6DS3TRCDriver, TickWraparound)
{
  // 最初の WHO_AM_I を 1 回失敗させて、retry_ms の待ちも通す
  FakeBus plain;
  plain.now = 1000;
  plain.fail_id_reads = 1;
  LSM6DS3TRCDriver plain_driver(plain, TestConfig());
  LSM6DS3TRCSample s = {};
  const int plain_ticks = TickUntilSample(plain_driver, plain, s);
  ASSERT_GT(plain_ticks, 0);

  // 一周する位置を、待ちの始まりと終わりのあいだに順に置く
  for (uint32_t before_wrap = 0; before_wrap <= static_cast<uint32_t>(plain_ticks) + 2;
    ++before_wrap)
  {
    const uint32_t start = 0u - before_wrap;
    FakeBus wrap;
    wrap.now = start;
    wrap.fail_id_reads = 1;
    LSM6DS3TRCDriver wrap_driver(wrap, TestConfig());
    ASSERT_EQ(TickUntilSample(wrap_driver, wrap, s),
        plain_ticks) << "wraps after " << before_wrap << " ms";
    ASSERT_EQ(wrap.ops.size(), plain.ops.size());
    for (size_t i = 0; i < wrap.ops.size(); ++i) {
      ASSERT_EQ(wrap.ops[i].t - start,
          plain.ops[i].t - 1000u) << "wraps after " << before_wrap << " ms, op " << i;
    }
  }
}

TEST(LSM6DS3TRCDriver, ResetWriteFailureRestarts)
{
  FakeBus bus;
  bus.fail_write_reg = 0x12;
  bus.fail_writes = 1;
  LSM6DS3TRCDriver driver(bus, TestConfig());
  LSM6DS3TRCSample s = {};
  ASSERT_GT(TickUntilSample(driver, bus, s), 0);
  EXPECT_EQ(driver.GetErrorCount(), 1u);
  EXPECT_EQ(driver.GetReinitCount(), 1u);
  ExpectWrite(bus.ops[1], 0x12, 0x01);
  ExpectRead(bus.ops[2], 0x0F, 1);
  EXPECT_EQ(bus.ops[2].t - bus.ops[1].t, 50u);
}

TEST(LSM6DS3TRCDriver, ErrorsDuringSettleRestart)
{
  FakeBus bus;
  bus.fail_data_reads = 5;
  LSM6DS3TRCDriver driver(bus, TestConfig());
  LSM6DS3TRCSample s = {};
  ASSERT_GT(TickUntilSample(driver, bus, s), 0);
  EXPECT_TRUE(driver.IsRunning());
  EXPECT_EQ(driver.GetErrorCount(), 5u);
  EXPECT_EQ(driver.GetReinitCount(), 1u);
}

}  // namespace rabcl
