# 1 台のモーター（ロボマス / 鰯）の状態。値は MotorCommand と同じ単位

uint8 TYPE_UNKNOWN = 0    # フィードバックがまだない
uint8 TYPE_M3508 = 1
uint8 TYPE_M2006 = 2
uint8 TYPE_IWASHI_BLDC = 3
uint8 TYPE_IWASHI_BDC = 4 # ブラシ付き

# fault（ロボマス）。次のモード指令で解除
uint8 FAULT_NONE = 0
uint8 FAULT_OFFLINE = 1   # ESC のフィードバックが 100 ms 来ない
uint8 FAULT_FOLLOWING = 2 # 位置の参照と実際の位置の差が follow_err_deg を超えた
uint8 FAULT_OVERTEMP = 3  # 温度が temp_max 以上
# fault（鰯。ServoCanProtocol.h の SCP_FAULT_*）
uint8 IWASHI_FAULT_OVERCURRENT = 1  # 過電流・ドライバの異常。原因を取り除いて MODE_OFF を送ると解除
uint8 IWASHI_FAULT_ESTOP = 2        # 非常停止中
uint8 IWASHI_FAULT_ALIGNING = 3     # BLDC のアライメント中（待てば消える）
uint8 IWASHI_FAULT_BAD_CONFIG = 4   # 基板の設定値の異常
uint8 IWASHI_FAULT_NOT_DRIVE = 5    # 制御基板が DRIVE でない

string name
uint8 id                  # ロボマス：robomasK の K、鰯：iwashiK の K（1〜16）
uint8 type                # TYPE_*
bool online               # フィードバック（ロボマス）/ 状態（鰯）が来ている
bool configured           # 設定が届いている（鰯：設定ファイルの値と基板の値が一致している）
bool ready                # 動作の指令を受け付けられる
bool homed                # 位置指令を受け付けられる（鰯は非常停止のたびに false になる）
bool homing               # ホーミング中
bool trajectory           # 軌道を実行中
uint8 mode                # MotorCommand.MODE_*（軌道の実行中は MODE_POSITION）。255 = その他
uint8 fault               # 0 = なし。種類によって上の FAULT_* / IWASHI_FAULT_*
uint8 temperature         # degC（ロボマス。C610 と鰯は 0）
float64 position          # deg
float32 velocity          # rpm
float32 current           # mA（実測）
float64 ref_position      # deg（ロボマスの位置の参照。鰯は .nan）
float32 ref_velocity      # rpm（ロボマスの速度ループへの指令。鰯は .nan）
float32 cmd_current       # mA（ロボマスの ESC への電流指令。鰯は .nan）
float32 voltage           # V（鰯の電源電圧。ロボマスは .nan）
