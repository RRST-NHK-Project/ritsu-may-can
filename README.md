# Ritsu may CAN

キャチロボ2026「Ritsu may CAN」を PS4 コントローラで動かすソフト。2026-12-13 の BKC 学園祭の操縦体験に使う。

実機ではまだ動かしていない（2026-12-03 時点）。モータの役割と歯数は CAD から読んだ。向き・速さ・範囲・ID・サーボの0の位置は仮の値で、ファイルの中に【仮】と書いてある。初めて実機につなぐ時は [docs/bringup.md](docs/bringup.md) の順に進める。

## 構成

```
PS4 ──USB── PC                                     創機立動基板（SOKI、XIAO ESP32-S3）1枚
            joy_node → robot_node → ros2can ──USB── CAN ─┬─ DM2325（腕の伸縮 r）
                                                         └─ DM3519（根本の回転 θ）
                                                    ENC1 コネクタ ── サーボの変換基板 ── STS3215 ×5、STS3032 ×3
```

| 番号 | 軸の名前 | サーボ | 動かす所 |
|---|---|---|---|
| 1 | `wrist` | STS3215 | 腕の先で、手先全体を水平に回す |
| 2 | `z` | STS3215（多回転） | 手先の上下。ラックで1回転 75.4 mm |
| 3 | `push` | STS3215（多回転） | 中央のハンドのワークを押し出す棒。1回転 75.4 mm |
| 4・5 | `right_turn` `left_turn` | STS3215 | 左右のハンドの旋回 |
| 6・7・8 | `center_tilt` `right_tilt` `left_tilt` | STS3032 | スポンジの付いた枠を起こす・寝かす |

| 場所 | 中身 |
|---|---|
| `ritsumaycan_control/config/robot.yaml` | 向き・速さ・範囲・ボタン・姿勢・半自動。**普段変えるのはここだけ** |
| `ritsumaycan_control/ritsumaycan_control/controller.py` | 始動・停止・手動・半自動の中身 |
| `ritsumaycan_control/ritsumaycan_control/sts_tool.py` | サーボの ID を調べ、設定する道具 |
| `firmware/ritsumaycan_211/src/config.hpp` | DAMIAO とサーボの ID、速さと力の上限 |
| `firmware/ritsumaycan_211/src/sts_task.cpp` | サーボの動かし方。勝手に動かないための決まりを先頭に書いた |
| `firmware/ritsumaycan_211/host_sim/` | 同じファームのソースを PC で動かす模擬環境 |

`damiao.cpp` などは ros2can の `feature/damiao-per-motor-maxvel`（fdfa8c6）から写した。DM3519 の発煙の後に入った暴走の見張りが main に無いため。

## 準備

`ros2can` と同じワークスペースに置く。`ros2can` は 2026-11-07 以降の main を使う（それより前は、指令が最大0.2秒ほど遅れる）。

```bash
sudo apt install ros-jazzy-joy python3-pyqt5 python3-serial
```

```bash
git clone https://github.com/RRST-NHK-Project/ritsu-may-can.git ~/ros2_ws/src/ritsu-may-can
```

```bash
cd ~/ros2_ws && colcon build --symlink-install --packages-select ros2can ritsumaycan_control && source install/setup.bash
```

ESP32 への書き込み（ros2can は止めておく）:

```bash
cd firmware/ritsumaycan_211 && ~/.platformio/penv/bin/pio run -t upload
```

## 動かす

```bash
ros2 launch ritsumaycan_control ritsumaycan.launch.py mode:=taiken
```

| mode | 使う時 | 速さ | R1 |
|---|---|---|---|
| `chosei`（既定） | 調整。全部の軸 | 0.3倍 | 押している間だけ動く |
| `tesaki` | 手先のサーボを1つずつ調整 | 0.3倍 | 押している間だけ動く |
| `taiken` | 来場者の体験。腕・上下・押し込みだけ | 0.5倍 | 不要（小さい子が押しながら操作するのは難しいため） |
| `jitsuen` | 部員の実演。全部の軸 | 1倍 | 押している間だけ動く |

来場者が触るボタンでモードは変わらない。変える時は起動し直す。

別の端末で状態を見る。始動できない時は理由が出る。

```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 topic echo --field data /ritsumaycan/status
```

### 操作

| ボタン | 動き |
|---|---|
| OPTIONS を1秒長押し | 始動（スティックを離しておく）。サーボは今の角度で力が入る |
| **OPTIONS を押す** | **停止**。DAMIAO は脱力、サーボは力を入れたままその場で止まる |
| SHARE を1秒長押し（停止中） | 今の姿勢を原点にする |
| PS を1秒長押し（停止中） | サーボの力を抜く。**手先が落ちるので、支えてから押す** |

| 入力 | `taiken` | `chosei`・`jitsuen` | `tesaki` |
|---|---|---|---|
| 左スティック左右 | 根本の回転 θ | 根本の回転 θ | 左ハンドの旋回 |
| 左スティック上下 | 腕の伸縮 r | 腕の伸縮 r | 左ハンドの起こし |
| 右スティック上下 | 手先の上下 | 手先の上下 | 手先の上下 |
| 右スティック左右 | | 手首の回転 | 手首の回転 |
| △・× | 押し込み棒を引く・出す | 同左 | 同左 |
| 十字の左右 | | 左右のハンドの旋回（同時） | 右ハンドの旋回 |
| 十字の上下 | | 3つの枠の起こし（同時） | 右ハンドの起こし |
| L1・L2 | | | 中央ハンドの起こし |

- コントローラは USB の有線で使う。無線は電波が切れた時に、最後の入力が数秒残ることがある。
- `robot_node` を2つ起動しない。互いの指令を上書きし合う。

### 原点

体験と実演のモードは、原点セットをしないと始動しない。次の姿勢にそろえて SHARE を長押しする。機体に印を付けておく。

- 腕: 中央が回転の中心の真上にあり、手先が正面を向く
- 上下（Z）: 一番上
- 押し込み棒: 一番引っ込めた所

θ・r・Z・押し込みは、電源を切ると何回転目かを忘れる。画面に「原点を取り消しました」と出たら付け直す。残りの6つのサーボは1回転以内しか動かないので、`center` を一度合わせれば済む。

## 動く範囲

| 軸 | モータ1回転で | 根拠 | 範囲【仮】 |
|---|---|---|---|
| θ | 120° | プーリ 20歯→60歯 | ±60° |
| r | 94.2 mm | 歯車 モジュール1・30歯とラック | ±300 mm |
| Z・押し込み | 75.4 mm | 歯車 モジュール1.5・16歯とラック | Z 130 mm、押し込み 80 mm |

この範囲で、手先は回転の中心から最大 約1.1 m、腕の後ろ端は最大 約0.9 m まで届く。囲いはその外に置く。**腕の後ろ側も振れるので、操縦者を真後ろに立たせない。**

CAD の r の歯車はラックから約4 mm 離れて描かれている。実機の歯車が30歯でないかもしれないので、`per_turn` は実機で測って合わせる。

## 止まる仕組み

| 起きたこと | 止めるもの | 時間の目安 |
|---|---|---|
| OPTIONS を押した | robot_node | すぐ |
| コントローラが抜けた | robot_node | 0.5秒 |
| robot_node・ros2can が落ちた、USB が抜けた | ESP32（生存カウンタが止まる） | 0.3秒 |
| DAMIAO・サーボの故障、返事の途絶 | ESP32 と robot_node（全部止める） | 0.1〜0.5秒 |
| サーボだけ電源が入り直した | ESP32（そのサーボへ目標を送らない） | すぐ |
| DAMIAO が指令と逆に速く回る（暴走） | ESP32 | 0.2秒 |
| ESP32 が固まった・CAN線が抜けた | DAMIAO は自分で止まる。サーボは最後の目標で止まる | 0.1秒 |

どれで止まっても、通信が戻っただけでは動き出さない。OPTIONS の長押しで始動し直す。サーボが「止まったまま」の時は、PS の長押しで解除してから始動する。

止まってもサーボの力は入ったままなので、**手や物が挟まった時は、サーボの電源を切る**。電源スイッチは操縦者の横に置く。

## 姿勢の切り替えと半自動

`robot.yaml` の `controls` の `toggle` に姿勢を並べると、ボタンを押すたびに切り替わる。`sequences` に動作を並べ、使うモードの `sequences` に名前を足すと、ボタン1つで順に動く。途中でスティックや他のボタンに触ると、その場で止まって手動に戻る。どちらも中身は空で、実機の角度が決まってから書く。

## 実機なしで試す

ファームのソースを PC 用にビルドし、ESC とサーボの代わりをつないで動かす。PS4 コントローラだけあれば操作を試せる。

```bash
make -C firmware/ritsumaycan_211/host_sim
```

```bash
ros2 launch ritsumaycan_control ritsumaycan.launch.py mode:=taiken sim:=$(pwd)/firmware/ritsumaycan_211/host_sim/ritsumaycan_sim
```

重さ・摩擦・発熱・配線の不良は再現しない。

## テスト

設定やコードを変えたら実行する（約45秒）。`robot.yaml` と `config.hpp` の食い違いも見つける。

```bash
cd ritsumaycan_control && python3 -m pytest test
```

本物の ros2can を挟んだ通しの確認（約50秒。実機はつながない）:

```bash
python3 ritsumaycan_control/test/e2e_ros2can.py
```

## サーボの資料

- レジスタと通信: [ST Servo Memory Map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation)、[Servo Communication Protocol](https://docs.waveshare.com/Servo_Communication_Protocol)
- STS3215（7.4V 品）の定格: [仕様書の英訳](https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf)
- 多回転の時の位置と目標の数え方、目標を書くと力が入ること: [go-st3215](https://github.com/frifox/go-st3215) の実機での報告。このチームの実機では未確認

## ライセンス

MIT。`firmware/` の一部は [ros2can](https://github.com/RRST-NHK-Project/ros2can)（MIT）による。
