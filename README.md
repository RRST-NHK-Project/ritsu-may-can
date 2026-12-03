# **ritsu-may-can**

## 1. 概要

立命館大学ロボット技術研究会（RRST）NHKプロジェクトの、キャチロボバトルコンテスト2026 出場機「Ritsu may CAN」の制御リポジトリです。PS4 コントローラで機体を操縦する ROS 2 パッケージと、マイコンのファームウェアを管理しています。2026年12月13日の BKC 学園祭で、来場者の操縦体験に使います。

> **現在の状態（2026-12-03）**: PC 上の模擬環境で動作を確認した段階で、実機では未確認です。機体のハードウェアは改修中のため、配線・軸の割り当て・数値は変わることがあります。確定していない値には、設定ファイルの中で【仮】と付けています。

主な機能:

- PS4 コントローラによる10軸の手動操縦（腕2軸 + 手先8軸）
- 調整・体験・実演で、速さと使える軸を切り替え
- 通信の途絶・モータの故障・暴走を見つけて停止し、人が始動し直すまで動かさない
- ボタン1つで決めた姿勢や動作の列を実行する半自動（動作の中身は実機に合わせて記述）
- 本物のファームウェアのソースを PC で動かす模擬環境（実機不要）

---

## 2. 動作環境

| 項目 | 内容 |
|:---|:---|
| OS | Ubuntu 24.04 LTS |
| ROS | ROS 2 Jazzy |
| 通信 | [ros2can](https://github.com/RRST-NHK-Project/ros2can)（2026-11-07 以降の main） |
| マイコン | 創機立動基板（XIAO ESP32-S3）1枚 |
| ファームの書き込み | PlatformIO |
| コントローラ | DualShock 4（USB 有線） |

> **注意**: `/dev/ttyACM*` を使うには、ユーザーが `dialout` グループに入っている必要があります。`sudo usermod -aG dialout $USER` を実行し、ログインし直してください。

---

## 3. セットアップとビルド

### 3.1 リポジトリのクローン

`ros2can` と同じワークスペースに置きます。`ros2can` が既にある場合は、1つ目の `clone` を飛ばしてください。

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/RRST-NHK-Project/ros2can.git
git clone https://github.com/RRST-NHK-Project/ritsu-may-can.git
```

### 3.2 依存パッケージの導入とビルド

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/ros2can src/ritsu-may-can --ignore-src -r -y
colcon build --symlink-install --packages-select ros2can ritsumaycan_control
source install/setup.bash
```

`rosdep` が `ros2can: Cannot locate rosdep definition for [ament_python]` と表示することがありますが、残りの導入は続くので問題ありません。

`--symlink-install` を付けると、設定ファイル `robot.yaml` を書き換えた後にビルドし直す必要がありません。

### 3.3 ファームウェアの書き込み

`ros2can` を止めてから書き込みます。

```bash
cd ~/ros2_ws/src/ritsu-may-can/firmware/ritsumaycan_211
pio run -t upload
```

`pio` が見つからない時は、`~/.platformio/penv/bin/pio` を使ってください。

---

## 4. 使い方

> **初めて実機につなぐ時は、先に [立ち上げ手順](docs/bringup.md) を上から順に進めてください。**

### 4.1 起動

```bash
ros2 launch ritsumaycan_control ritsumaycan.launch.py mode:=taiken
```

| mode | 用途 | 動かせる軸 | 速さ | R1（デッドマン） |
|:---|:---|:---|:---|:---|
| `chosei`（既定） | 調整 | 全軸 | 0.3倍 | 押している間だけ動く |
| `tesaki` | 手先のサーボを1つずつ調整 | 手先 | 0.3倍 | 押している間だけ動く |
| `taiken` | 来場者の体験 | 腕・上下・押し込み | 0.5倍 | 不要 |
| `jitsuen` | 部員の実演 | 全軸 | 1倍 | 押している間だけ動く |

モードは起動時に決まり、コントローラからは変えられません。

機体の状態は別の端末で確認できます。始動できない時は、その理由も表示します。

```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 topic echo --field data /ritsumaycan/status
```

### 4.2 始動と停止

| ボタン | 動作 |
|:---|:---|
| SHARE を1秒長押し（停止中） | 今の姿勢を原点にする |
| OPTIONS を1秒長押し（停止中） | 始動する。スティックは離しておく |
| **OPTIONS を押す（運転中）** | **停止する** |
| PS を1秒長押し（停止中） | サーボの力を抜く。**手先が落ちるので、支えてから押す** |

`taiken` と `jitsuen` は、原点を決めるまで始動しません。次の姿勢にそろえて SHARE を長押しします。

- 腕: 中央が回転の中心の真上にあり、手先が正面を向く
- 手先の上下: 一番上
- 押し込み棒: 一番引っ込めた位置

電源を切ると原点は消えます。「原点を取り消しました」と表示された時も、付け直してください。

### 4.3 操縦

| 入力 | `taiken` | `chosei`・`jitsuen` | `tesaki` |
|:---|:---|:---|:---|
| 左スティック左右 | 根本の回転 | 根本の回転 | 左ハンドの旋回 |
| 左スティック上下 | 腕の伸縮 | 腕の伸縮 | 左ハンドの起こし |
| 右スティック上下 | 手先の上下 | 手先の上下 | 手先の上下 |
| 右スティック左右 | — | 手首の回転 | 手首の回転 |
| × / △ | 押し込み棒を出す / 引く | 押し込み棒を出す / 引く | 押し込み棒を出す / 引く |
| 十字キー左右 | — | 左右のハンドの旋回 | 右ハンドの旋回 |
| 十字キー上下 | — | 3つのハンドの起こし | 右ハンドの起こし |
| L1 / L2 | — | — | 中央ハンドの起こし |

割り当て・向き・速さ・動く範囲は [robot.yaml](ritsumaycan_control/config/robot.yaml) で変えられます。姿勢の切り替え（`toggle`）と半自動（`sequences`）の書き方も、同じファイルのコメントにあります。

### 4.4 実機なしで試す

ファームウェアのソースを PC 用にビルドし、モータとサーボの代わりをつないで動かします。必要なのは PS4 コントローラだけです。重さ・摩擦・発熱・配線の不良は再現しません。

```bash
cd ~/ros2_ws/src/ritsu-may-can
make -C firmware/ritsumaycan_211/host_sim
ros2 launch ritsumaycan_control ritsumaycan.launch.py mode:=taiken sim:=$(pwd)/firmware/ritsumaycan_211/host_sim/ritsumaycan_sim
```

---

## 5. 安全

### 5.1 使う時の決まり

- モータとサーボの電源スイッチを操縦者の横に置き、担当を1人付けてください。
- 停止してもサーボの力は入ったままです（手先を落とさないため）。**手や物が挟まった時は、サーボの電源を切ってください。**
- 今の範囲の設定では、回転の中心から手先が最大 約1.1 m、腕の後ろ端が最大 約0.9 m まで届きます。囲いはその外に置き、真後ろに人を立たせないでください。
- コントローラは USB の有線で使ってください。無線は電波が切れた時に、最後の入力が数秒残ることがあります。
- `robot_node` を2つ起動しないでください。互いの指令を上書きし合います。

### 5.2 自動で止まる条件

| 起きたこと | 止めるもの | 時間の目安 |
|:---|:---|:---|
| コントローラの入力が途絶えた | `robot_node` | 0.5秒 |
| `robot_node`・`ros2can` が落ちた、USB が抜けた | ESP32 | 0.3秒 |
| モータ・サーボの故障、返事の途絶 | ESP32 と `robot_node` | 0.1〜0.5秒 |
| DAMIAO が指令と逆向きに速く回った（暴走） | ESP32 | 0.2秒 |
| サーボだけ電源が入り直した | ESP32 | 次の周期（20 ms） |
| ESP32 が止まった、CAN 線が抜けた | DAMIAO 自身。サーボは最後の目標の位置で止まる | 0.1秒 |

どの条件で止まっても、通信が戻っただけでは動き出しません。OPTIONS の長押しで始動し直します。時間は PC 上の模擬環境と設定値によるもので、実機では未計測です。

---

## 6. 構成

### 6.1 システム構成

```
 [PS4 コントローラ]
        │ USB
 [PC]  joy_node ──/joy──► robot_node ──serial_tx_211──► ros2can
                                     ◄──serial_rx_211──    │ USB
                                                           ▼
 [創機立動基板（ESP32-S3）]  ├─ CAN  ──► DM3519（根本の回転）、DM2325（腕の伸縮）
                             └─ UART ──► サーボの変換基板 ──► STS3215 ×5、STS3032 ×3（手先）
```

### 6.2 軸

| 番号 | `robot.yaml` の名前 | 動き | モータ | モータ1回転あたり |
|:---|:---|:---|:---|:---|
| モータ1 | `r` | 腕の伸縮 | DM2325 | 94.2 mm（モジュール1・30歯とラック） |
| モータ2 | `theta` | 根本の回転 | DM3519 | 120°（プーリ 20歯→60歯） |
| サーボ1 | `wrist` | 手首の回転 | STS3215 | 360° |
| サーボ2 | `z` | 手先の上下 | STS3215（多回転） | 75.4 mm（モジュール1.5・16歯とラック） |
| サーボ3 | `push` | ワークの押し込み | STS3215（多回転） | 75.4 mm（モジュール1.5・16歯とラック） |
| サーボ4 | `right_turn` | 右ハンドの旋回 | STS3215 | 360° |
| サーボ5 | `left_turn` | 左ハンドの旋回 | STS3215 | 360° |
| サーボ6 | `center_tilt` | 中央ハンドの起こし | STS3032 | 360° |
| サーボ7 | `right_tilt` | 右ハンドの起こし | STS3032 | 360° |
| サーボ8 | `left_tilt` | 左ハンドの起こし | STS3032 | 360° |

番号は `config.hpp` の `DAMIAO_MOTORS` と `STS_SERVOS` の行の順番で、CAN やサーボの ID とは別です。モータの役割と歯数は、2026年12月3日時点の CAD から読み取ったものです。

### 6.3 ディレクトリ

| パス | 説明 |
|:---|:---|
| `ritsumaycan_control/` | PC 側の ROS 2 パッケージ（Python） |
| `ritsumaycan_control/config/robot.yaml` | 向き・速さ・範囲・ボタン・半自動の設定。**普段変えるのはこのファイルだけ** |
| `ritsumaycan_control/ritsumaycan_control/controller.py` | 始動・停止・手動・半自動の処理（ROS に依存しない） |
| `ritsumaycan_control/ritsumaycan_control/sts_tool.py` | サーボの ID を調べ、設定する道具 |
| `firmware/ritsumaycan_211/` | ESP32-S3 のファームウェア（PlatformIO、`DEVICE_ID` 211） |
| `firmware/ritsumaycan_211/src/config.hpp` | モータとサーボの ID、速さと力の上限 |
| `firmware/ritsumaycan_211/host_sim/` | ファームウェアを PC で動かす模擬環境 |
| `docs/bringup.md` | 実機の立ち上げ手順（確認の順番と合格の条件） |

---

## 7. テスト

設定やコードを変えたら実行してください。約45秒かかります。`robot.yaml` と `config.hpp` の食い違いも検出します。

```bash
cd ~/ros2_ws
colcon test --packages-select ritsumaycan_control
colcon test-result --verbose --test-result-base build/ritsumaycan_control
```

`ros2can` を挟んだ通しの確認もできます。約50秒かかります。実機はつながないでください。

```bash
python3 ~/ros2_ws/src/ritsu-may-can/ritsumaycan_control/test/e2e_ros2can.py
```

---

## 8. 参考資料

- DAMIAO の使い方: [damiao_ctrl 開発ガイド](https://github.com/RRST-NHK-Project/rrst-ros2-ws/tree/develop/damiao_ctrl/docs)
- サーボのレジスタと通信: [ST Servo Memory Map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation)、[Servo Communication Protocol](https://docs.waveshare.com/Servo_Communication_Protocol)
- STS3215（7.4V 品）の定格: [仕様書の英訳](https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf)
- サーボの多回転時の挙動: [go-st3215](https://github.com/frifox/go-st3215) の実機での報告（挙動の参考にしたもので、コードは使っていません）

---

## 9. ライセンス

このリポジトリは [MIT License](LICENSE) のもとで公開しています。

`firmware/ritsumaycan_211/src/` のうち次のファイルは、同じく MIT License の [ros2can](https://github.com/RRST-NHK-Project/ros2can)（`feature/damiao-per-motor-maxvel` ブランチ、`fdfa8c6`）をもとにしています。

- `damiao.cpp`、`damiao.hpp`、`runaway_guard.hpp`、`twai_util.cpp`、`twai_util.hpp`
- `serial_task.cpp`、`serial_task.hpp`、`status_led.cpp`、`status_led.hpp`
- `config.hpp`、`defs.hpp`、`frame_data.cpp`、`frame_data.hpp`、`main.cpp`

---

## 10. クレジット

Developed by NHK Project, RRST, Ritsumeikan University, Japan (2026)
- 公式サイト: https://www.rrst.jp
- X (Twitter): https://x.com/RRST_BKC

![Logo](https://www.rrst.jp/img/logo.png)
