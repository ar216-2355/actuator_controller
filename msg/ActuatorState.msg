# ~/state：制御基板と、設定で enable にしたすべてのアクチュエータの状態（10 ms ごと）

uint8 SYS_EMERGENCY = 0   # 非常停止スイッチ、~/emergency、またはホストとの通信断
uint8 SYS_READY = 1       # 安全だがスタートスイッチを OFF → ON していない
uint8 SYS_DRIVE = 2       # 指令どおりに動く

std_msgs/Header header
bool connected            # 制御基板とつながっている（false のとき下の値は使えない）
uint32 controller_ms      # 基板の時刻
uint8 system_state
bool start_switch         # スタートスイッチ ON
bool ems                  # 非常停止スイッチが入っている
bool host_emergency       # ~/emergency で止めている
bool need_switch_cycle    # スタートスイッチを一度 OFF にすれば DRIVE になる

MotorState[] motors       # ロボマス（robomas1〜16 の順）、続いて鰯（iwashi1〜16 の順）
