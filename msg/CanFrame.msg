# CAN1〜3 のフレーム（~/can_tx で送信、~/can_rx で受信）
# 受信：CAN1/CAN2 のロボマスのフィードバック（標準 ID 0x201〜0x208）は来ない
# 受信：設定した鰯（iwashiK）の状態・応答も来ない
# 送信：CAN1/CAN2 のロボマス指令 ID（0x1FE / 0x1FF / 0x200 / 0x2FE / 0x2FF）、全バスの 0x000 / 0x001、
#       設定した鰯の指令・設定値・経路の ID（0x300〜0x32F）は拒否する

std_msgs/Header header    # 受信時刻（送信では使わない）
uint8 bus                 # 1〜3
uint32 id
bool is_extended          # 29 bit ID
bool is_rtr               # リモートフレーム
uint8 dlc                 # 0〜8
uint8[8] data
