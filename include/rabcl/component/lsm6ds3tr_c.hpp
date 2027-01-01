// LSM6DS3TR-C（ST の 6 軸 IMU。ジャイロと加速度）。
//   LSM6DS3TRC        レジスタ番地と生データの換算（バスに依らない）
//   LSM6DS3TRCBus     レジスタを読み書きする口（実装は使う側が持つ）
//   LSM6DS3TRCDriver  初期化、周期の読み出し、失敗したときのやり直しの状態機械（時計とバスは外から渡す）
// 設定は 1 通り: 出力レート 1.66 kHz、ジャイロ ±2000 dps（ローパスフィルタ LPF1、帯域 315 Hz）、加速度 ±8 g
#ifndef RABCL__COMPONENT__LSM6DS3TR_C_HPP_
#define RABCL__COMPONENT__LSM6DS3TR_C_HPP_

#include <cstdint>

namespace rabcl
{

struct LSM6DS3TRCSample
{
  float gyro[3];   // [rad/s] センサの軸 x, y, z
  float accel[3];  // [m/s^2] センサの軸 x, y, z。止まっているとき、上向きに +1 g
};

class LSM6DS3TRC
{
public:
  static constexpr uint8_t REG_WHO_AM_I = 0x0F;
  static constexpr uint8_t REG_CTRL1_XL = 0x10;
  static constexpr uint8_t REG_CTRL2_G = 0x11;
  static constexpr uint8_t REG_CTRL3_C = 0x12;
  static constexpr uint8_t REG_CTRL4_C = 0x13;
  static constexpr uint8_t REG_CTRL6_C = 0x15;
  static constexpr uint8_t REG_OUT_TEMP_L = 0x20;  // 2 バイト
  static constexpr uint8_t REG_OUTX_L_G = 0x22;    // 12 バイト。ジャイロ x, y, z、加速度 x, y, z（下位が先）
  static constexpr uint8_t WHO_AM_I_VALUE = 0x6A;
  static constexpr uint8_t DATA_LEN = 12;

  static constexpr uint8_t CTRL3_C_SW_RESET = 0x01;
  static constexpr uint8_t CTRL3_C_BDU_IF_INC = 0x44;  // 読んでいる間に値が変わらない、続けて読むとレジスタが進む
  static constexpr uint8_t CTRL4_C_LPF1_SEL_G = 0x02;  // ジャイロのローパスフィルタ（LPF1）を入れる
  static constexpr uint8_t CTRL6_C_FTYPE_315HZ = 0x00;  // 出力レート 1.66 kHz のとき、帯域 315 Hz
  static constexpr uint8_t CTRL1_XL_1K66_8G = 0x8C;
  static constexpr uint8_t CTRL2_G_1K66_2000DPS = 0x8C;

  static constexpr float GYRO_DPS_PER_LSB = 0.070f;    // ±2000 dps のとき 70 mdps/LSB
  static constexpr float ACCEL_G_PER_LSB = 0.000244f;  // ±8 g のとき 0.244 mg/LSB
  static constexpr float STANDARD_GRAVITY = 9.80665f;  // [m/s^2]
  static constexpr float TEMP_LSB_PER_DEG_C = 256.0f;
  static constexpr float TEMP_OFFSET_DEG_C = 25.0f;

  // REG_OUTX_L_G から読んだ 12 バイトを、物理量に直す
  static void Parse(const uint8_t raw[DATA_LEN], LSM6DS3TRCSample & out);
  // REG_OUT_TEMP_L から読んだ 2 バイトを、温度 [℃] に直す
  static float TemperatureC(const uint8_t raw[2]);
};

class LSM6DS3TRCBus
{
public:
  virtual ~LSM6DS3TRCBus() = default;
  // reg から len バイト読む。成功したら true
  virtual bool Read(uint8_t reg, uint8_t * data, uint8_t len) = 0;
  // reg に 1 バイト書く。成功したら true
  virtual bool Write(uint8_t reg, uint8_t value) = 0;
};

struct LSM6DS3TRCConfig
{
  uint32_t reset_wait_ms = 10;            // ソフトウェアリセットから設定を書くまで
  uint32_t settle_ms = 100;               // 設定を書いてから、値を使い始めるまで
  uint32_t retry_ms = 100;                // 初期化に失敗したあと、やり直すまで
  uint32_t max_consecutive_errors = 100;  // 読み出しがこれだけ続けて失敗したら、初期化からやり直す
};

// 動き:
//   1. WHO_AM_I を読む。読めない、または値が合わなければ、何も書かずに retry_ms 後に読み直す
//   2. リセットを書き、reset_wait_ms 待ってから、設定を書く
//   3. settle_ms の間は、読んだ値を捨てる
//   4. そのあとは、Tick のたびに 12 バイトを読み、換算して true を返す
//   5. 読み出しが max_consecutive_errors 回続けて失敗したら、1 に戻る。
//      リセットと設定の書き込みに失敗したときは、retry_ms 後に 1 に戻る
class LSM6DS3TRCDriver
{
public:
  LSM6DS3TRCDriver(LSM6DS3TRCBus & bus, const LSM6DS3TRCConfig & config);

  // 1 周期に 1 回呼ぶ。バスの操作は 1 回に 1 つまで。使えるサンプルが取れたら true
  bool Tick(uint32_t now_ms, LSM6DS3TRCSample & sample);
  // settle_ms が明けて、読み出しを続けている（初期化の途中と、やり直しの間は false）。
  // 読み出しが続けて失敗していても、やり直しに入るまでは true
  bool IsRunning() const {return state_ == State::RUNNING;}
  // バスの読み書きが失敗した回数（累積）。WHO_AM_I の値がちがうのは数えない
  uint32_t GetErrorCount() const {return error_count_;}
  // リセットを書いたあとから、1 に戻った回数（累積）
  uint32_t GetReinitCount() const {return reinit_count_;}

private:
  enum class State : uint8_t {CHECK_ID, WAIT_RETRY, RESET, WAIT_RESET, CONFIGURE, SETTLE, RUNNING};

  bool ReadSample(uint32_t now_ms, LSM6DS3TRCSample & sample);
  void Restart(uint32_t now_ms, bool wait);

  LSM6DS3TRCBus & bus_;
  LSM6DS3TRCConfig config_;
  State state_ = State::CHECK_ID;
  uint32_t mark_ms_ = 0;         // 待ちの始まり
  uint8_t config_index_ = 0;     // 次に書く設定
  uint32_t consecutive_errors_ = 0;
  uint32_t error_count_ = 0;
  uint32_t reinit_count_ = 0;
};

}  // namespace rabcl

#endif  // RABCL__COMPONENT__LSM6DS3TR_C_HPP_
