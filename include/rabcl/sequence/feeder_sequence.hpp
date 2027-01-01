#ifndef RABCL__SEQUENCE__FEEDER_SEQUENCE_HPP_
#define RABCL__SEQUENCE__FEEDER_SEQUENCE_HPP_

#include <cstdint>

#include "rabcl/component/st3215.hpp"
#include "rabcl/controller/feeder.hpp"
#include "rabcl/controller/jam_recovery.hpp"

namespace rabcl
{
struct FeederSequenceConfig
{
  uint8_t servo_id;
  uint32_t response_timeout_ms;  // サーボの応答待ち
  FeederConfig feeder;
  JamRecoveryConfig recovery;
  float phase_offset;            // [count] 穴が合うときのサーボの絶対角
  float align_tolerance;         // [count] 後ろの穴に合わせるとき、次の穴がこの距離以内なら、そこへ進む
  uint16_t step_speed;           // [count/s] 装填のステップ
  uint16_t recovery_speed;       // [count/s] 復旧の戻し / 進め直しと、位相合わせ
  uint8_t acc;                   // ST3215 の ACC。0 は加速の制限なし
  uint32_t status_period_ms;     // 状態を読む間隔
  uint32_t connect_period_ms;    // 接続に失敗したとき、次に試すまでの間隔
  uint32_t fail_limit;           // 通信の失敗が続いてこの回数になったら、接続からやり直す
};

enum class FeederSequenceState : uint8_t
{
  NOT_READY,  // サーボとつながっていない。connect_period_ms ごとに接続を試す
  READY
};

struct FeederSequenceStatus
{
  FeederSequenceState state = FeederSequenceState::NOT_READY;
  int32_t cells = 0;           // 送ったセル数（逆転は負）
  int32_t sent_counts = 0;     // 送ったカウントの合計
  uint32_t moves = 0;          // 装填の Move が通った回数
  uint32_t move_fail = 0;      // Move が失敗した回数
  uint32_t timeouts = 0;       // 応答のタイムアウトの累計
  uint8_t last_error = 0;      // 応答の ERR
  uint8_t mode = 0xFF;         // 接続したときに読んだ MODE レジスタ（0xFF = 未読）
  int32_t align_position = 0;  // [count] 接続したときの絶対角
  int16_t align_steps = 0;     // 接続したときに、穴へ合わせるために送った相対ステップ
  bool status_ok = false;      // 最後の状態の読みが通った
  St3215Status servo = {};     // 最後に読めた状態
  JamRecovery::State jam_state = JamRecovery::State::NORMAL;
  uint8_t jam_tries = 0;        // 進め直しの失敗 + ジャム起因の再接続の回数
  uint32_t recoveries = 0;      // 自動復旧で NORMAL に戻れた回数
  uint32_t jams = 0;            // JAMMED になった回数
  uint32_t recovery_moves = 0;  // 復旧の Move が通った回数
};

// ST3215 で回す装填の手順。接続と位相合わせ、1 セルずつの送り、詰まりの復旧、通信が切れたときの再接続。
// 接続: Ping → トルク OFF → 位置モードで絶対角を読む → ステップモード → トルク ON → 穴へ合わせる
// （モードの往復で EEPROM を 2 回書く）。
// 別のタスクから GetStatus の中身を読むときは、Step のあとに写しを取り、その写しを使う側で排他する
class FeederSequence
{
public:
  FeederSequence(St3215Port & port, const FeederSequenceConfig & config);

  // 設定が使えるか。起動時に見る。使えないなら、Step はサーボに触らない
  bool IsValid() const;
  // 10 ms ごとに呼ぶ。サーボの応答を待つ間は戻らない。
  // command_lost の間は mode を STOP とみなし、まだ送っていない 1 セルも捨てる
  void Step(Feeder::Mode mode, bool command_lost, int64_t now_us);

  const FeederSequenceStatus & GetStatus() const {return status_;}

private:
  void StepNotReady(int64_t now_ms, float now_s);
  void StepReady(Feeder::Mode mode, int64_t now_ms, float now_s);
  bool Connect(float now_s);
  bool Recover(const St3215Status & servo, int64_t now_ms, float now_s);  // 再接続へ移ったら true
  bool SendRecoveryMove(int16_t move);
  void Disconnect();
  void UpdateStatus();

  FeederSequenceConfig config_;
  St3215 servo_;
  Feeder feeder_;
  JamRecovery recovery_;
  JamRecovery::Action action_ = {};  // 最後の読みの判定。次の読みまで使う
  FeederSequenceStatus status_;
  bool connect_tried_ = false;
  int64_t last_connect_ms_ = 0;
  int64_t last_read_ms_ = 0;
  uint32_t consecutive_fail_ = 0;
  int16_t pending_move_ = 0;    // 通らなかった復旧の Move。次の Step で送り直す
  bool jam_reconnect_ = false;  // 再接続の理由が詰まり
};
}  // namespace rabcl

#endif  // RABCL__SEQUENCE__FEEDER_SEQUENCE_HPP_
