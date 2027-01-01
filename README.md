# rabcl
[![CI](https://github.com/rabbits-robotics/rabcl/actions/workflows/ci.yml/badge.svg)](https://github.com/rabbits-robotics/rabcl/actions/workflows/ci.yml)

Rabbits Common Library。モータ・センサのドライバ、制御器、上位コントローラとの通信プロトコルを、ファームウェア（STM32 / ESP32）と ROS 2 の両方から使う C++17 ライブラリ。

## 構成

| ディレクトリ | 内容 |
|---|---|
| `component/` | モータ、センサのドライバ。CAN のモータの基底クラスと、その派生クラスの DAMIAO（DM2325 / DM3507 / DM4310）と LK、BNO055（IMU）、LSM6DS3TR-C（IMU）、ST3215（バスサーボ）、JGA25-370（エンコーダ付き DC モータ）、LD-20MG（サーボ） |
| `controller/` | 制御器。首（Yaw、Pitch）の制御、オムニ 4 輪の足回りの制御と速度分配、車輪の指令の加速の上限、重力補償付き PD、4 本脚の制御、脚の 4 節リンクの運動学と姿勢、脚のダンパ、胴体姿勢の推定、ジャイロと加速度からの姿勢の推定（相補フィルタ）、ジンバル、装填と詰まりの復旧、指令途絶の監視、角度の指令が動く速さ、決まった動きの並び（試験用） |
| `interface/` | モータとの通信のフレーム定義。LK / DAMIAO の CAN ペイロードの組み立てと解析 |
| `monitor/` | 途絶や異常の監視。関節のフィードバックの途絶と停止の判定 |
| `protocol/` | 上位コントローラ ⇔ ファームウェアの共通プロトコル。フレーム化、メッセージの Encode / Decode、受信パーサ |
| `sequence/` | 決まった順に進める手順。ST3215 で回す装填（接続と位相合わせ、送り、詰まりの復旧、再接続） |
| `utils/` | 共通の型、関節への指示と状態の型、数値ユーティリティ、センサの軸の対応、応答（遅れ、行き過ぎ、収まり）の測定、処理時間の集計 |

`interface/` の `Uart` と `utils/` の `Info` は、共通プロトコルより前の旧形式。新しいファームウェアは `protocol/` を使う。

## 使い方

### ファームウェアから

STM32（PlatformIO + STM32Cube）は `lib/` に入れる。PlatformIO が `lib/` 以下を自動でビルドする。

```bash
git submodule add https://github.com/rabbits-robotics/rabcl.git lib/rabcl
```

ESP32（PlatformIO + ESP-IDF）は `components/` に入れ、`src/CMakeLists.txt` の `REQUIRES` に `rabcl` を足す。`CMakeLists.txt` が ESP-IDF のコンポーネントとしても動く。

```bash
git submodule add https://github.com/rabbits-robotics/rabcl.git components/rabcl
```

### ROS 2 から

`rabbits_ws` の `default_package_list.repos` と、`rabbits_bringup` の `機体名.repos` に追加する。

## ビルド・テスト

```bash
colcon build --packages-select rabcl
colcon test --packages-select rabcl
colcon test-result --verbose
```

テストは `test/` に gtest で置いている。コード整形は ament の uncrustify に従う。

## 設計方針

- 特定のマイコンや OS に依存しない（`<cstdint>` と標準ライブラリだけを使う）。ファームウェアと ROS 2 で同じコードを使うため
- 機体固有の値（CAN ID、ゲイン、ピン）は持たない。機体側のリポジトリに置き、引数や設定の構造体で渡す
- 通信の実体（CAN コントローラ、UART）は持たない。ペイロードの組み立てと解析だけを行い、送受信と ID の振り分けは各ファームウェアが行う
- バスやサーボとの入出力は抽象クラス越しにする。テストで偽物に差し替え、実機なしで論理を検証するため
- 共通プロトコルで機体ごとに違うのは、関節番号と名前の対応だけ。この対応も rabcl は持たない
- クラスを足すときは、ユニットテストとセットにする。複数の機体から使われ、1 つの変更の影響範囲が大きいため

設計の経緯は [docs/](./docs/) にある。

## ライセンス

MIT。[LICENSE](./LICENSE) を参照。
