# 軌道（MotorCommand.MODE_TRAJECTORY）の経由点・終点。基板がこの点の間を 1 kHz で 3 次補間する
float64 time       # 軌道の開始からの時刻 [s]。0 より大きく、点ごとに増えていくこと
float64 position   # 位置 [deg]
float32 velocity   # その点での速度 [rpm]。.nan なら前後の点から自動で計算（最後の点は 0）
