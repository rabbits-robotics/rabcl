# ディレクトリの分け方を、役割で決める（設計）

日付: 2027-01-01

## 目的

`controller/` に 17 クラスが平らに並び、共通の制御を足すとさらに 4 つ増える。姿勢の推定や指令の途絶の監視のように、制御器ではないものも入っている。何がどこにあるかを、フォルダの名前で分かるようにする。

## 決まったこと

`component/`、`interface/`、`protocol/`、`utils/` はそのままにし、`controller/` を 5 つに分ける。5 つは `component/` と同じ階層に並べる。

| フォルダ | 役割 | 中身（＋ はこれから作るもの） |
|---|---|---|
| `estimator/` | 測った値や指令の列から、姿勢や速さを出す | `body_attitude`、`attitude_filter`、`angle_rate` |
| `kinematics/` | 形の計算。時間が関係しない | `omni_drive`、`leg_linkage`、`body_posture`、`gimbal` |
| `controller/` | 目標と今の値から、指令を作る | `angle_pid`、`pd_gravity_ff`、`leg_damper`、`wheel_ramp`、`view_target`、＋`neck_controller`、＋`omni_chassis`、＋`leg_suspension` |
| `sequence/` | 手順を順に進める | `feeder`、`jam_recovery`、`motion_sequence`、＋`feeder_sequence` |
| `monitor/` | 途絶や異常を見張る | `command_watchdog`、`joint_monitor` |

- 置き場所は「何をするものか」で決める。どの部位で使うかでは決めない
- `common/` は作らない。中身が名前で分からず、行き先に迷ったものが溜まる
- `view_target`（動かした量をためて目標を作る）と `angle_rate`（指令の動く速さを出す）は、きれいには当てはまらないので、一番近い所に置く
- 脚のクラスは `kinematics/` と `controller/` に分かれる。ファイル名の `leg_` で探す

## 移す順番

移すと `#include` のパスが変わり、使っている側も直すことになる。2 回に分ける。

1. 新しく作るクラスと、まだどこからも使っていない `joint_monitor` は、最初から新しい場所に置く
2. 残りの 16 個は、gamma_turret_fw を共通のクラスへ置き換えるときに、使っている側（ROS 2 のパッケージとファームウェア）と同時に移す。その前に予定している機体の試験で使うものを、試験の前に変えないため

## 比べた案

| 案 | 採らなかった理由 |
|---|---|
| 機体の部位（首、脚、装填など）で分ける | 制御は部位をまたいで使い回す。部位に依らないもののための `common/` が要り、そこが大きくなり続ける |
| `controller/` の中に、役割のフォルダを作る | 推定や形の計算は制御器ではない |
| 分けない | 21 個が平らに並ぶ |
