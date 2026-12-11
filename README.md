# actuator_controller

ロボマス制御基板（G474_robomas_controller）と USB でつなぎ、ロボマスと、CAN の先にある鰯（iwashi1 モータ基板）を ROS 2 から名前で動かすパッケージ。

| 種類 | パラメータ | つなぎ方 | 制御 |
|---|---|---|---|
| ロボマス（M3508 / M2006） | `robomas1`〜`robomas16` | CAN1 / CAN2 | PID・軌道を制御基板が 1 kHz で計算 |
| 鰯（BLDC / ブラシ付き） | `iwashi1`〜`iwashi16` | CAN1〜3 | 電流・速度・位置・軌道を鰯が 1 kHz で計算 |

- **細かい仕様（タイムアウト、異常時の動作、パラメータの全項目など）は [docs/specification.md](docs/specification.md)**
- 通信の仕様：`G474_robomas_controller/docs/protocol_v3.md`（USB）、`iwashi1/docs/can_protocol.md`（鰯の CAN）
- 制御基板は鰯の CAN フレームを中継するだけなので、鰯の設定・指令の再送・ホーミング・軌道の送り込みは、このノード（`iwashi_axes.hpp`）が行う
- 次のファイルはファームウェアと同じもの。**変更せず**、ファームウェア側を変えたらコピーし直す

  | ファイル | コピー元 |
  |---|---|
  | `include/actuator_controller/rbm_protocol.h` | `G474_robomas_controller/Core/Inc/` |
  | `include/actuator_controller/ServoCanProtocol.h` | `iwashi1/Core/Inc/App/Comm/` |
  | `include/actuator_controller/iwashi_host.h`、`src/iwashi_host.c` | `iwashi1/host/` |

- `robomas_controller`（ロボマスだけのパッケージ）とは同じ USB ポートを使うので、同時に起動しない

## 実行
```bash
ros2 launch actuator_controller actuator_controller.launch.py
ros2 launch actuator_controller actuator_controller.launch.py port_name:=/dev/ttyACM0 config:=/path/to/my_params.yaml
```
基板を抜き差ししたり、制御基板や鰯が再起動したりしても、自動でつなぎ直して設定を送り直す。

## 動かすまでの流れ
1. 制御基板を DRIVE にする：非常停止スイッチを解除し、ノードが動いている状態でスタートスイッチを **OFF → ON** にする（ON のまま起動した場合は一度 OFF にする）
2. 必要ならホーミングする（下記）
3. `~/command` に指令を送る

DRIVE でなくなると、ロボマスも鰯も OFF になる。指令は忘れるので、DRIVE に戻っても前の指令では動き出さない。ノードが止まって 500 ms たつと、制御基板は非常停止になる。

## topic / action / service
| 名前 | 型 | 内容 |
|---|---|---|
| `/actuator_controller/command` | `actuator_controller/ActuatorCommand` | モーターへの指令（下記） |
| `/actuator_controller/emergency` | `std_msgs/Bool` | `true` 停止、`false` 解除（解除後はスタートスイッチを OFF → ON） |
| `/actuator_controller/state` | `actuator_controller/ActuatorState` | 制御基板と、enable にしたモーターの状態（10 ms ごと、名前つき） |
| `/joint_states` | `sensor_msgs/JointState` | 位置など。SI（rad、rad/s、effort = 電流 [A]） |
| `/actuator_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | 軌道（rad、rad/s）。ロボマスと鰯を混ぜてよい |
| `/actuator_controller/home` | `std_srvs/Trigger` | `homing.method` を設定したモーターのホーミングを始める |
| `/actuator_controller/save_iwashi` | `std_srvs/Trigger` | 鰯の設定を Flash に保存する（下記） |
| `/actuator_controller/can_tx` | `actuator_controller/CanFrame` | CAN1〜3 へ送信（設定した鰯への指令 ID は拒否） |
| `/actuator_controller/can_rx` | `actuator_controller/CanFrame` | CAN1〜3 から受信したフレーム（ロボマスと、設定した鰯を除く） |

## 指令（`~/command`）
`ActuatorCommand` の `motors`（`MotorCommand` の配列）に、動かしたいモーターの分を入れる。`name` に `robomasK.name` か `iwashiK.name` を書く（ロボマスは `name` を空にして番号 `motor_id` 1〜16 でも指定できる）。値は関節（ロボマス：ロータ ÷ `gear`、鰯：出力軸）の値。

| mode | target | 送り方 | ロボマス | 鰯 |
|---|---|---|---|---|
| 0 OFF | ― | 脱力。鰯の異常の解除もこれ | ○ | ○ |
| 1 CURRENT | 電流 [mA] | 送り続ける。止まると OFF | ○ | ○ |
| 2 VELOCITY | 速度 [rpm] | 送り続ける。止まると減速して HOLD | ○ | ○ |
| 3 POSITION | 目標位置 [deg] | 1 回でよい。`speed_limit` [rpm] で移動速度を制限（0 = 設定の上限） | ○ | ○ |
| 4 HOLD | ― | 減速して今の位置を保持 | ○ | ○ |
| 5 TRAJECTORY | `points`（経由点・終点） | 1 回でよい（下記） | ○ | ○ |
| 6 VOLTAGE | 電圧 [V] | 送り続ける。止まると OFF | × | ブラシ付きのみ |
| 7 HOMING | 鰯だけ：速度 [rpm]（0 = 設定どおり） | 1 回でよい | ○ | ○ |

- 「送り続ける」指令は、ノードが `stream_period_ms`（20 ms）ごとに再送する。ROS 側からの指令が `command_timeout_ms`（500 ms）来なければ止める。続けて動かすときは指令を送り続ける（`ros2 topic pub -r 10 ...`）
- 受け付けられない指令は、理由を警告に出して捨てる
- 鰯の CURRENT には速度の上限がない。無負荷だと一気に加速する

```bash
# lift（ロボマスでも鰯でも同じ書き方）を 300 rpm で回し続ける
ros2 topic pub -r 10 /actuator_controller/command actuator_controller/msg/ActuatorCommand \
  "{motors: [{name: lift, mode: 2, target: 300.0}]}"

# arm を 90 度へ（60 rpm まで）
ros2 topic pub --once /actuator_controller/command actuator_controller/msg/ActuatorCommand \
  "{motors: [{name: arm, mode: 3, target: 90.0, speed_limit: 60.0}]}"
```

### C++ から
```cpp
#include "actuator_controller/msg/actuator_command.hpp"
using actuator_controller::msg::ActuatorCommand;
using actuator_controller::msg::MotorCommand;

auto pub = create_publisher<ActuatorCommand>("/actuator_controller/command", 10);
ActuatorCommand cmd;
MotorCommand m;
m.name = "lift";
m.mode = MotorCommand::MODE_VELOCITY;
m.target = 300.0f;                       // [rpm]
cmd.motors.push_back(m);
pub->publish(cmd);
```
使う側の package.xml に `<depend>actuator_controller</depend>`、CMakeLists.txt で `find_package(actuator_controller REQUIRED)` と `ament_target_dependencies(<target> actuator_controller)`。指令の作り方の例は `actuator_sample` にある。

### 軌道追従
`points` の `time` [s]・`position` [deg]・`velocity` [rpm] を通るように、基板が 3 次補間する。点の数に制限はない（送りきれない分はノードが少しずつ送る）。`velocity` を `.nan` にすると前後の点から自動で決める。
```bash
ros2 topic pub --once /actuator_controller/command actuator_controller/msg/ActuatorCommand "{motors: [
  {name: arm, mode: 5, points: [
    {time: 1.0, position: 90.0, velocity: 20.0},
    {time: 2.0, position: 30.0, velocity: 0.0}]}]}"
```
- 1 つのメッセージの中で時刻の並びが同じモーターは、同時に動き出す。アクションの軌道も同じ
- **鰯を含む軌道は、動き出しが 150 ms 遅れる**（先に経由点を送っておくため。一緒に動くロボマスも待たせる）
- 鰯の点の間隔は 1 ms〜32.7 s、速度は 1 rpm 刻みになる。速度は `vel_max` で制限される
- ロボマスの軌道は同時に 4 本まで
- どれか 1 台が失敗すると、その軌道のほかのモーターも HOLD にして中断する
- アクションの feedback の `desired` / `error` は、鰯の分が `.nan`（鰯は参照位置を返さない）

## ホーミング
`robomasK.homing.*` / `iwashiK.homing.*` で設定し、`~/home` か `MODE_HOMING` で始める（`auto: true` なら DRIVE になったとき自動）。終わったかどうかは `~/state` の `homed` / `homing` で分かる。

| method | 動き |
|---|---|
| `hard_stop` | 突き当てまで回して、そこを `position_deg` とする（鰯は基板の突き当て原点出しを使う） |
| `here` | 今の位置を `position_deg` とする |

**鰯は、非常停止のたびに原点を失う**（スイッチ、`~/emergency`、ノードの停止・再起動、USB の抜け）。原点がない間は `homed: false` で、位置・軌道の指令を受け付けない。READY（スタートスイッチ OFF）では失わない。

## 鰯の設定
`iwashiK` に `bus`（1〜3）と `board`（基板番号 1〜16）を書く。

- **書いた項目だけ**を、つながるたびに鰯へ送る（RAM なので、鰯の電源を切ると消える）。書かない項目は鰯の Flash の値のまま
- `ros2 param set` で変えるとすぐ鰯へ送る。動作中のゲイン調整にも使える
- `enc_cpr`・`enc_dir`・`pole_pairs`・`motor_kv`・`gear`・`out_dir` は、反映に鰯の再起動が必要なので自動では書かない。鰯の値と違う間はエラーを出し、動作の指令を受け付けない（`configured: false`）。モーターを OFF にして次を実行すると、書き込み・保存・再起動まで行う

  ```bash
  ros2 service call /actuator_controller/save_iwashi std_srvs/srv/Trigger
  ```
  enable にしたすべての鰯が対象で、設定ファイルのほかの項目も一緒に Flash に保存される。再起動すると原点は取り直しになり、BLDC はアライメントで軸が少し動く
- `estop_watch` は常に 1 にし、単独モードは解除する（制御基板の非常停止で必ず止まるように）
- 感触（HAPTIC）の機能は ROS からは使わない

鰯をたくさんつなぐときは CAN3 を使うとよい（CAN1 / CAN2 はロボマスの通信と帯域を分け合う）。ロボマス 8 台のバスは、フィードバック 500 Hz でもそれだけで 7〜8 割を使う。

**ESC のフィードバックは 500 Hz に設定する。** M2006 で位置を使うときは `vel_max_rpm` を 12000 ÷ `gear` 以下にする（ロータが 15000 rpm を超えると位置がずれる。理由は [仕様書 2.3](docs/specification.md#23-ロボマスのフィードバック周波数)）。

## 状態（`~/state`）
`motors` に、enable にしたものがロボマス → 鰯の順に並ぶ。名前（`name`）で探して使う。
- `connected`：制御基板とつながっているか（false のときはほかの値を使わない。つながっていない間も 100 ms ごとに出す）
- `online` 通信できている、`configured` 設定が届いている、`ready` 動作の指令を受け付けられる、`homed` 位置の指令を受け付けられる
- `mode`・`fault`・`position` [deg]・`velocity` [rpm]・`current` [mA]・`voltage` [V]（鰯の電源電圧）など

## パラメータ（`config/actuator_params.yaml`）
ロボットのモーターの設定はすべてこのファイルに書く。**使うものだけ書けばよい**。項目の説明は yaml の先頭にある。
- 実数のパラメータには小数点を付ける（`gear: 36` ではなく `gear: 36.0`）。鰯の基板の設定値だけはどちらでもよい
- `name` はすべてのモーターで重ならないようにする（重なるとエラーを出す）
- `status_display: true` で端末に 200 ms ごとに状態の表を出す

## USB ポート（udev）
```bash
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", SYMLINK+="actuator_controller"' | sudo tee /etc/udev/rules.d/99-actuator-controller.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
ls -l /dev/actuator_controller     # /dev/actuator_controller -> ttyACM0 のように出れば成功
```

## 実機なしで試す
`tools/sim_controller.py` が制御基板と鰯のまねをする（モーターは理想的に動く）。
```bash
ros2 run actuator_controller sim_controller.py /tmp/sim_controller --iwashi 3:1:bdc --wall 7
ros2 launch actuator_controller actuator_controller.launch.py port_name:=/tmp/sim_controller
```
`sim_controller.py` の端末で `ready` / `drive` / `stop`（非常停止）と打つと、スイッチの操作になる。

## テスト
```bash
colcon test --packages-select actuator_controller && colcon test-result --verbose
```
`test/test_rbm_codec.cpp` で USB のフレーム、`test/test_iwashi_axes.cpp` で鰯の管理（設定・再送・停止・ホーミング・軌道・保存）を、模擬した鰯を相手に確かめている。
