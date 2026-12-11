# 1 台のモーターへの指令。ロボマス（パラメータ robomasK）と鰯（iwashiK）のどちらにも使える
# 値は関節（ロボマス：ロータ ÷ gear、鰯：出力軸）の値

uint8 MODE_OFF = 0        # 脱力。鰯の異常（過電流など）の解除もこれ
uint8 MODE_CURRENT = 1    # target = 電流 [mA]       。送り続ける（止まると OFF）
uint8 MODE_VELOCITY = 2   # target = 速度 [rpm]      。送り続ける（止まると HOLD）
uint8 MODE_POSITION = 3   # target = 目標位置 [deg]  。1 回でよい（着いたら保持）
uint8 MODE_HOLD = 4       # 減速して今の位置を保持
uint8 MODE_TRAJECTORY = 5 # points（経由点・終点）を通る軌道。1 回でよい。終点に着いたら HOLD
uint8 MODE_VOLTAGE = 6    # 鰯のブラシ付きモータだけ。target = 電圧 [V]。送り続ける（止まると OFF）
uint8 MODE_HOMING = 7     # ホーミングを始める。1 回でよい。設定の homing.* を使う
                          # 鰯は target = 突き当てへ向かう速度 [rpm]（符号で向き）も指定できる（0 = 設定どおり）

string name               # モーターの名前（パラメータ robomasK.name / iwashiK.name）。空なら motor_id を使う
uint8 motor_id            # name が空のとき：ロボマスの番号 1〜16（1〜8 = CAN1 の ESC ID 1〜8、9〜16 = CAN2 の ESC ID 1〜8）
uint8 mode
float32 target
float32 speed_limit       # MODE_POSITION のときの移動速度の上限 [rpm]。0 = 設定の上限（ロボマス vel_max_rpm、鰯 vel_max）
TrajectoryPoint[] points  # MODE_TRAJECTORY のときの経由点と終点（target は使わない）
