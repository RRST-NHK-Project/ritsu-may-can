# Ritsu may CAN

キャチロボ2026「Ritsu may CAN」を PS4 コントローラで動かすソフト。2026-12-13 の BKC 学園祭の操縦体験に使う。

実機ではまだ動かしていない（2026-12-03 時点）。配置・向き・速さ・モータの ID は仮の値で、ファイルの中に【仮】と書いてある。初めて実機につなぐ時は [docs/bringup.md](docs/bringup.md) の順に進める。

## 構成

```
PS4 ──USB── PC                                     創機立動基板（SOKI、XIAO ESP32-S3）1枚
            joy_node → robot_node → ros2can ──USB── CAN ─┬─ DM2325
                                                         └─ DM3519
                                                    SERVO1 コネクタ ── サーボ
                                                    ENC1・ENC2 コネクタ ── MD ── DCモータ2つ
                                                    SW2・SW3 コネクタ ── リミットスイッチ（任意）
```

| 場所 | 中身 |
|---|---|
| `ritsumaycan_control/config/robot.yaml` | 配置・向き・速さ・ボタン・半自動。**普段変えるのはここだけ** |
| `ritsumaycan_control/ritsumaycan_control/controller.py` | 始動・停止・手動・半自動の中身 |
| `firmware/ritsumaycan_211/src/config.hpp` | モータの ID、速度と出力の上限、サーボの範囲 |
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
| `chosei`（既定） | 調整・動作確認 | 0.3倍 | 押している間だけ動く |
| `taiken` | 来場者の体験 | 0.5倍 | 不要（小さい子が押しながら操作するのは難しいため） |
| `jitsuen` | 部員の実演 | 1倍 | 押している間だけ動く |

来場者が触るボタンでモードは変わらない。変える時は起動し直す。

別の端末で状態を見る。始動できない時は理由が出る。

```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 topic echo /ritsumaycan/status
```

### 操作

| ボタン | 動き |
|---|---|
| OPTIONS を1秒長押し | 始動（スティックを離しておく） |
| **OPTIONS を押す** | **停止**。DAMIAO は脱力、DC は出力0、サーボは角度を保つ |
| SHARE を1秒長押し（停止中） | 今の姿勢を原点にする |
| 左スティック左右 | DM2325【仮】 |
| 右スティック上下 | DM3519【仮】 |
| 十字上・下 | DC1【仮】 |
| △・× | DC2【仮】 |
| ○ | サーボの位置を切り替える【仮】 |

- 停止すると DAMIAO は脱力する。上下に動く軸に使っていると、腕が落ちる。
- モータの電源を入れ直すと原点は消える。画面に「原点を取り消しました」と出たら付け直す。
- コントローラは USB の有線で使う。無線は電波が切れた時に、最後の入力が数秒残ることがある。
- `robot_node` を2つ起動しない。互いの指令を上書きし合う。

## 止まる仕組み

| 起きたこと | 止めるもの | 時間の目安 |
|---|---|---|
| OPTIONS を押した | robot_node | すぐ |
| コントローラが抜けた | robot_node | 0.5秒 |
| robot_node が落ちた | ESP32（生存カウンタが止まる） | 0.3秒 |
| ros2can が落ちた | ESP32 | 0.3秒 |
| モータの故障・返事の途絶 | ESP32 と robot_node（全部止める） | 0.2〜0.5秒 |
| DAMIAO が指令と逆に速く回る（暴走） | ESP32 | 0.2秒 |
| ESP32 が固まった・CAN線が抜けた | DAMIAO は自分で止まる。**DC は止まらないことがある** | 0.1秒 |

どれで止まっても、通信が戻っただけでは動き出さない。OPTIONS の長押しで始動し直す。
ESP32 の電源が落ちると MD の PWM 線が浮く。DC が止まるかは MD しだいなので、bringup の手順で確かめる。最後の手段はモータの電源スイッチ。

## 半自動

`robot.yaml` の `sequences` に動作を並べ、使うモードの `sequences` に名前を足すと、ボタン1つで順に動く。途中でスティックや他のボタンに触ると、その場で止まって手動に戻る。DC モータには回転を測る物が付いていないので、時間かリミットスイッチで止める。

## 実機なしで試す

ファームのソースを PC 用にビルドし、ESC とモータの代わりをつないで動かす。PS4 コントローラだけあれば操作を試せる。

```bash
make -C firmware/ritsumaycan_211/host_sim
```

```bash
ros2 launch ritsumaycan_control ritsumaycan.launch.py mode:=taiken sim:=$(pwd)/firmware/ritsumaycan_211/host_sim/ritsumaycan_sim
```

重さ・摩擦・発熱・配線の不良は再現しない。

## テスト

設定やコードを変えたら実行する（約20秒）。`robot.yaml` と `config.hpp` の食い違いも見つける。

```bash
cd ritsumaycan_control && python3 -m pytest test
```

本物の ros2can を挟んだ通しの確認（約40秒。実機はつながない）:

```bash
python3 ritsumaycan_control/test/e2e_ros2can.py
```

## ライセンス

MIT。`firmware/` の一部は [ros2can](https://github.com/RRST-NHK-Project/ros2can)（MIT）による。
