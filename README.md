# **ritsu-may-can**

## 1. 概要

立命館大学ロボット技術研究会（RRST）NHKプロジェクトの、キャチロボバトルコンテスト2026 出場機「Ritsu may CAN」の制御リポジトリです。PS4 コントローラで機体を操縦する ROS 2 パッケージと、マイコンのファームウェアを管理しています。2026年12月13日の BKC 学園祭で、来場者の操縦体験に使います。

> **現在の状態（2026-12-13 昼）**: 根本の回転θと腕の伸縮 r は、12月11日に実機で PS4 から動かしました。12月13日に DAMIAO 用の基板が壊れて交換し、新しい基板と PC はつながりましたが、DAMIAO との CAN の通信はまだ戻っていません。手先の腕の DC モータとサーボは、基板が指令どおりに出しているのに、実機ではまだ動いていません（原因を調べている途中）。確定していない値には、設定ファイルの中で【仮】と付けています。

主な機能:

- PS4 コントローラによる手動操縦（腕の回転と伸縮、手先の向きと上下、2本の腕の開閉）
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
| マイコン | 創機立動基板（XIAO ESP32-S3）2枚（DAMIAO 用と手先用） |
| ファームの書き込み | PlatformIO（platform は espressif32@6.12.0 = Arduino コア 2.0.17 に固定） |
| コントローラ | DualShock 4（Bluetooth） |

> **注意**: `/dev/ttyACM*` を使うには、ユーザーが `dialout` グループに入っている必要があります。`sudo usermod -aG dialout $USER` を実行し、ログインし直してください。

> **コントローラのペアリング**: 初回だけ、SHARE と PS ボタンを同時に長押しし、ライトバーが速く点滅したら、PC の Bluetooth の設定で「Wireless Controller」を選んでください。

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

基板は2枚で、同じソースを役目を変えて書き込みます。`ros2can` を止めてから書き込んでください。`ros2 run ros2can ros2can` の画面を開いている時も閉じます（開いていると「port is busy」で失敗します）。

書き込む前に、`config.hpp` の `MD_SUPPLY_MV` が MD の電源の電圧（今は 24V 直結で 24000）と同じか確かめてください。この値は PC 側からは分からず、試験でも照合できません。実際より低いと、腕のモータに指令より高い電圧がかかります。

| 基板 | ID | 書き込むファーム | つなぐ物 |
|:---|:---|:---|:---|
| DAMIAO 用 | 211 | `env:base` | CAN（DAMIAO 2台）。TERM のジャンパーを付ける |
| 手先用 | 212 | `env:hand` | ENC1・ENC2（MD）、MULTI1・MULTI2（サーボ）、XT30（サーボの電源）。CAN は使わない |

```bash
cd ~/ros2_ws/src/ritsu-may-can/firmware/ritsumaycan_211
ls -l /dev/serial/by-id/      # 基板ごとの番号（Espressif_..._XX:XX:...）が分かる
pio run -e base -t upload --upload-port /dev/serial/by-id/<DAMIAO 用の基板>
pio run -e hand -t upload --upload-port /dev/serial/by-id/<手先用の基板>
```

書き込んだら毎回、ros2can を止めたまま、基板が名乗る番号と CAN の状態を読んで、入っているビルドを確かめてください。基板には何も送りません。

```bash
ros2 run ritsumaycan_control whoami
```

| 番号 | CAN | 入っているビルド |
|:---|:---|:---|
| 211 | 動作中 | `env:base`（DAMIAO 用） |
| 212 | 停止 | `env:hand`（手先用） |
| 212 | 動作中 | `env:one`（1枚で全部。基板が壊れた時の予備。`robot.yaml` は `device_id: 212` にし、`hand_device_id` を消す） |

2026-12-13 には、CAN の線がささった基板に `env:hand` が入っていたのに気づかず、配線を長く探しました。

`/dev/ttyACM0`・`1` の番号は差した順で変わるので、`/dev/serial/by-id/` の名前で選んでください。どちらの基板か分からない時は、片方の USB を抜いて、消えた方を見ます。`pio` が見つからない時は、`~/.platformio/penv/bin/pio` を使ってください。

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
| `ude` | 手先の腕を1本ずつ調整 | 手先 | 0.3倍 | 押している間だけ動く |
| `taiken` | 来場者の体験 | 全軸 | 0.5倍 | 不要 |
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

`taiken` と `jitsuen` は、原点を決めるまで始動しません。次の姿勢にそろえて SHARE を長押しします。

- 腕: 中央が回転の中心の真上にあり、手先が正面を向く

手先のサーボは、`robot.yaml` の `center` で決めた角度が原点です。SHARE は要りません。
電源を切ると腕の原点は消えます。「原点を取り消しました」と表示された時も、付け直してください。

### 4.3 操縦

| 入力 | `chosei`・`taiken`・`jitsuen` | `ude` |
|:---|:---|:---|
| 左スティック左右 | 根本の回転 | — |
| 左スティック上下 | 腕の伸縮 | — |
| 右スティック左右 | 手先の向き | 手先の向き |
| 右スティック上下 | 手先の上下 | 手先の上下 |
| ○ / × | 手先の腕を開く / 閉じる（2本同時） | 手先の腕（ENC2）を開く / 閉じる |
| △ / □ | — | 右の腕（ENC1。配線して `right_arm` を `use: true` にした時だけ） |

2026-12-13 時点では、MD の信号は ENC2 の1組だけで、左右の腕のモータを MDD20A の MOTOR 1 に並列につなぐ計画です。そのため `robot.yaml` では `left_arm`（ラベル「手先の腕」）の1軸で両方を動かし、`right_arm` は `use: false` にしています。2本目のモータの向きは、`invert` ではなくモータの2本の線の入れ替えで合わせます。

手先の腕は、押している間だけ回ります。位置を測る物が付いていないので、開き切った所・閉じ切った所で止まりません。ボタンを離して止めてください。一押しで決まった時間だけ動かす時は、半自動の `dc` の動作を使います。

手先の腕にかける電圧には、モードの速さの倍率を掛けません（電圧を下げすぎるとモータが回り出さないため）。

割り当て・向き・速さ・動く範囲は [robot.yaml](ritsumaycan_control/config/robot.yaml) で変えられます。姿勢の切り替え（`toggle`）と半自動（`sequences`）の書き方も、同じファイルのコメントにあります。

### 4.4 実機なしで試す

ファームウェアのソースを PC 用にビルドし、DAMIAO の代わりをつないで動かします。必要なのは PS4 コントローラだけです。重さ・摩擦・発熱・配線の不良は再現しません。

```bash
cd ~/ros2_ws/src/ritsu-may-can
make -C firmware/ritsumaycan_211/host_sim
ros2 launch ritsumaycan_control ritsumaycan.launch.py mode:=taiken sim:=$(pwd)/firmware/ritsumaycan_211/host_sim/ritsumaycan_sim
```

---

## 5. 安全

### 5.1 使う時の決まり

- モータとサーボの電源スイッチを操縦者の横に置き、担当を1人付けてください。
- 停止してもサーボはその角度を保ちます（つかんだ物を落とさないため）。**手や物が挟まった時は、電源を切ってください。**
- ESP32 が固まった時、手先の腕の DC モータは最後の電圧のまま回り続けることがあります。USB が抜けて ESP32 の電源が落ちた時に止まるかは、モータドライバしだいです。どちらも電源スイッチで止めてください。
- 今の範囲の設定では、回転の中心から手先が最大 約1.1 m、腕の後ろ端が最大 約0.9 m まで届きます。根本の回転は ±180° なので、腕は全周に振れます。囲いは機体の周り全体に、その外側に置いてください。
- コントローラは Bluetooth でつなぎます。電波や電池が切れると、PC が切断に気付くまで（Bluetooth の既定では最大 約20秒）最後の入力が残り、その間は OPTIONS でも止められません。PC から数 m 以内で使い、電池を切らさないでください。コントローラが効かなくなったら、電源スイッチで止めてください。
- `robot_node` を2つ起動しないでください。互いの指令を上書きし合います。同じ `serial_tx_<ID>` に指令を出す `robot_node` が2つ、約2秒続けて見つかると、両方とも止まり、片方を止めるまで始動しません（ros2can も起動の途中で一瞬 `serial_tx` に出す側として現れるので、ノード名で見分けています）。

### 5.2 自動で止まる条件

| 起きたこと | 止めるもの | 時間の目安 |
|:---|:---|:---|
| コントローラの入力が途絶えた | `robot_node` | 0.5秒 |
| `robot_node`・`ros2can` が落ちた、USB が抜けた | ESP32 | 0.3秒 |
| DAMIAO の故障、返事の途絶 | ESP32 と `robot_node` | 0.2〜0.5秒 |
| DAMIAO が指令と逆向きに速く回った（暴走） | ESP32 | 0.2秒 |
| ESP32 が止まった、CAN 線が抜けた | DAMIAO 自身（DC は止まらないことがある。5.1） | 0.1秒 |
| `robot_node` の二重起動 | `robot_node` | 約1秒 |

止まった時、手先の腕の DC は0V になり、サーボはその角度を保ちます。DAMIAO は、運転中から止めた時は加速の上限で速度0まで減速し、1秒踏ん張ってから脱力します（腕が惰性で振れないように）。ただし、DAMIAO の故障・返事の途絶、DAMIAO 用の基板の途絶、二重起動で止めた時は、すぐ脱力します。

どの条件で止まっても、通信が戻っただけでは動き出しません。OPTIONS の長押しで始動し直します。時間は PC 上の模擬環境と設定値によるもので、実機では未計測です。

---

## 6. 構成

### 6.1 システム構成

```
 [PS4 コントローラ]
        │ USB
 [PC]  joy_node ──/joy──► robot_node ──serial_tx_211・212──► ros2can
                                     ◄──serial_rx_211・212──    │ USB 2本
                                                     ┌──────────┴──────────┐
                                                     ▼                     ▼
 [創機立動基板 DAMIAO 用（ID 211）]            [創機立動基板 手先用（ID 212）]
   └─ CAN ──► DM3519（根本の回転）、           ├─ MULTI1・2 ──► 手先の向きのサーボ（25kg）、手先の上下のサーボ
              DM2325（腕の伸縮）               ├─ ENC1・2 ──► モータドライバ（MDD20A）──► 手先の腕の DC モータ ×2
                                               └─ XT30 ◄── サーボの電源（DCDC で 6.0〜6.5V。MDD20A は 24V に直結）
```

基板は2枚とも同じ作りです（GitHub の [kicad-ws](https://github.com/RRST-NHK-Project/kicad-ws) の `XIAO/XIAO ESP32-S3-SMD`）。USB 端子を上にした時のコネクタの位置とピンの並びは次のとおりです。

| 印字 | 場所 | ピン（USB を上にした時の、上から） | 使い道 |
|:---|:---|:---|:---|
| ENC1 | 左上 | DIR（B、GPIO4）・PWM（A、GPIO3）・GND・5V | MD の DIR・PWM・GND。一番下の 5V はつながない。今は未配線 |
| ENC2 | 左の中 | DIR（B、GPIO6）・PWM（A、GPIO5）・GND・5V | MDD20A の DIR1（白）・PWM1（灰）・GND（紫）。空きピン（5V）のすぐ隣が GND |
| CAN1・CAN2 | 右上・右の中 | 5V・GND・CANH・CANL | DAMIAO。下の2本に赤（CANH）・黒（CANL）。2つは同じ線 |
| MULTI1 | 左下 | G・S（GPIO7）・E | サーボ1（手先の向き）。黒・茶・赤 |
| MULTI2 | 右下 | E・S（GPIO8）・G | サーボ2（手先の上下 Z）。赤・青・黒。**MULTI1 と上下が逆** |
| MULTI3 | 下の中 | E・S（GPIO9）・G（ピン番号の順。向きは未確認） | スイッチ（SW3） |
| XT30（EXT） | 中央の下寄り | GND・EXT | MULTI1〜3 の E に配る（DCDC の 6.0〜6.5V）。USB の 5V とはつながっていない |
| TERM | CAN2 の近く | ジャンパー | CAN の終端。DAMIAO 用の基板に付ける |

サーボの線は、ふつう真ん中が＋（赤）です。MULTI は真ん中が信号なので、並べ替えてからさしてください。12月12日・13日には、ここと MD の信号線のさし間違いで、モータが勝手に回ったり、動かなかったりしました。

### 6.2 軸

| 番号 | `robot.yaml` の名前 | 動き | モータ | 減速 |
|:---|:---|:---|:---|:---|
| モータ1 | `r` | 腕の伸縮 | DM2325 | モータ1回転で 94.2 mm（モジュール1・30歯とラック） |
| モータ2 | `theta` | 根本の回転 | DM3519 | モータ1回転で 120°（プーリ 20歯→60歯） |
| サーボ1 | `hand` | 手先の向き | 25kg の PWM サーボ | — |
| サーボ2 | `z` | 手先の上下 | PWM サーボ | — |
| DC1 | `right_arm` | 右の腕の開閉（今は `use: false`。ENC1 が未配線） | タミヤ 6速ギヤボックスHE（260モーター） | ギヤボックス 196.7:1、30歯→16歯で、腕まで約105:1 |
| DC2 | `left_arm` | 手先の腕の開閉（今は左右とも。MOTOR 1 に並列） | タミヤ 6速ギヤボックスHE（260モーター） | 同上 |

番号は `config.hpp` の `DAMIAO_MOTORS` と `PWM_SERVOS` の行の順番と、MD をつなぐコネクタ（DC1 = ENC1、DC2 = ENC2）です。モータは DAMIAO 用の基板、サーボと DC は手先用の基板につなぎます（サーボ1 = MULTI1、サーボ2 = MULTI2）。腕の回転と伸縮の歯数は 2026年12月3日の CAD から、手先の歯数は 12月11日の写真から読み取りました。

### 6.3 ディレクトリ

| パス | 説明 |
|:---|:---|
| `ritsumaycan_control/` | PC 側の ROS 2 パッケージ（Python） |
| `ritsumaycan_control/config/robot.yaml` | 向き・速さ・範囲・ボタン・半自動の設定。**普段変えるのはこのファイルだけ** |
| `ritsumaycan_control/ritsumaycan_control/controller.py` | 始動・停止・手動・半自動の処理（ROS に依存しない） |
| `firmware/ritsumaycan_211/` | ESP32-S3 のファームウェア（PlatformIO。`env:base` が ID 211、`env:hand` が ID 212） |
| `firmware/ritsumaycan_211/src/config.hpp` | DAMIAO の ID、速さの上限、DC の電圧の上限、サーボのパルス幅と範囲 |
| `firmware/ritsumaycan_211/host_sim/` | ファームウェアを PC で動かす模擬環境（`ritsumaycan_sim` が ID 211、`ritsumaycan_sim_hand` が ID 212、`ritsumaycan_sim_one` が1枚で全部の ID 212） |
| `docs/bringup.md` | 実機の立ち上げ手順（確認の順番と合格の条件） |

---

## 7. テスト

設定やコードを変えたら実行してください。約25秒かかります。`robot.yaml` と `config.hpp` の食い違いも検出します。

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
- 手先の腕のギヤボックス: タミヤ 6速ギヤボックスHE の箱の性能表（電圧3V での値）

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
