/*
 * モータ基板(iwashi1) CANプロトコル定義
 *
 * このファイルはHALに依存しない。DKパネル・ROS 2側でも同じファイルをコピーして使う。
 * 説明は docs/can_protocol.md を参照。
 *
 * ■ ID(標準ID、11bit)の決め方
 *     ID = 0x300 | (種類 << 4) | (基板番号 - 1)
 *   上から 3 / 種類(0〜F) / 基板番号-1(0〜F) の3桁。例: 基板1の指令 = 0x300、基板16の状態 = 0x38F
 *
 *   種類   向き           内容
 *   0x0    ホスト→基板    指令(モードと目標値)
 *   0x1    ホスト→基板    設定値の読み書き・保存
 *   0x8    基板→ホスト    状態1(位置・速度)          STATE_PERIOD_MSごと
 *   0x9    基板→ホスト    状態2(電流・電圧・モード・異常) STATE_PERIOD_MSごと
 *   0xA    基板→ホスト    設定値の応答
 *
 * ■ データはすべてリトルエンディアン、DLC=8。floatはIEEE754単精度
 * ■ 単位: 位置[deg]・速度[rpm]は出力軸(モータ ÷ ギア比)、電流[A]・電圧[V]はモータ
 * ■ ロボマス制御基板(G474_robomas_controller)のCAN1〜CAN3のどこにつないでもよい(すべて1Mbps)。
 *   起動時は「制御基板モード」: 制御基板の通知(0x000 非常停止 / 0x001 値00 READY / 0x001 値01 DRIVE)に従い、
 *   DRIVEのときだけ動く(ESTOP_WATCH = 1 のとき)。
 *   SCP_OP_SOLO で「単独モード」にすると、通知に関係なく指令に従う(自分でCANフレームを送って動かす。再起動で戻る)
 */
#ifndef SERVO_CAN_PROTOCOL_H
#define SERVO_CAN_PROTOCOL_H

#include <stdint.h>

#define SCP_BOARD_MIN 1u
#define SCP_BOARD_MAX 16u

#define SCP_ID(func, board)  (0x300u | ((uint32_t)(func) << 4) | ((uint32_t)(board) - 1u))
#define SCP_IS_SCP_ID(id)    (((id) & 0x700u) == 0x300u)
#define SCP_FUNC_OF(id)      (((id) >> 4) & 0xFu)
#define SCP_BOARD_OF(id)     (((id) & 0xFu) + 1u)

/* 種類 */
enum
{
  SCP_FUNC_CMD         = 0x0, /* scp_cmd_t */
  SCP_FUNC_PARAM       = 0x1, /* scp_param_t */
  SCP_FUNC_TRAJ        = 0x2, /* scp_traj_point_t: 経路の通過点 */
  SCP_FUNC_STATE       = 0x8, /* scp_state_t */
  SCP_FUNC_STATE2      = 0x9, /* scp_state2_t */
  SCP_FUNC_PARAM_REPLY = 0xA, /* scp_param_t */
  SCP_FUNC_STATE3      = 0xB, /* scp_state3_t: 経路追従の状態(経路の状態がIDLEでない間だけ送る) */
};

/* 非常停止・DRIVEの通知(ロボマス制御基板が全バスに100msごと、変わったときはすぐ)。DLC 1
 *   0x000          非常停止(出力を止め、原点を忘れる。アライメントも待つ)
 *   0x001 値 0x00  READY   (出力を止める。原点は覚えたまま、アライメントはする)
 *   0x001 値 0x01  DRIVE   (指令に従う) */
#define SCP_ESTOP_STOPPED_ID  0x000u
#define SCP_ESTOP_RELEASED_ID 0x001u
#define SCP_ESTOP_DRIVE       0x01u /* 0x001の値のbit0 */
#define SCP_ESTOP_TIMEOUT_MS  300u /* 0x001がこの時間来なければ非常停止扱い */

/* ---------------------------------------------------------------- 指令 */
enum
{
  SCP_MODE_OFF      = 0, /* 出力しない(BLDC: 全相Hi-Z、BDC: 惰性)。異常の解除もこれ */
  SCP_MODE_VOLTAGE  = 1, /* 電圧[V]       (BDCのみ。BLDCでは無視) */
  SCP_MODE_CURRENT  = 2, /* 電流[A] */
  SCP_MODE_SPEED    = 3, /* 速度[rpm]     (ACC_MAXで加減速) */
  SCP_MODE_POSITION = 4, /* 位置[deg]     (VEL_MAX・ACC_MAXの台形速度で移動し、着いたら保持) */
  SCP_MODE_HAPTIC   = 5, /* 感触: 値 = SCP_HAPTIC_* の組み合わせ(足して同時に使える)。
                          * バネの中心はこのモードに入った位置 */
  SCP_MODE_HOMING   = 6, /* 突き当て原点出し: 値 = 速度[rpm](符号で向き)。HOME_CURRENTで壁に当たって
                          * 止まったら、その位置をHOME_OFFSETとし、位置モード(その場で保持)に変わる */
  SCP_MODE_TRAJ     = 7, /* 経路追従: 値 = 開始までの待ち[ms]。送ると経路を空にして待ち、その間に通過点(0x32n)を送る。
                          * 通過点を3次エルミート補間した位置・速度に、位置ループ(速度フィードフォワード付き)で付いていく。
                          * 最後の点(SCP_TRAJ_LAST)まで行くと位置モードに変わってそこを保持する */
  SCP_MODE_COUNT
};

/* ---------------------------------------------------------------- 経路(0x32n) */
#define SCP_TRAJ_QUEUE 64u      /* ためておける通過点の数 */
#define SCP_TRAJ_LAST  0x8000u  /* dt_ms のbit15: この点で経路が終わる */
typedef struct
{
  float    position_deg; /* 位置[deg] */
  int16_t  speed_rpm;    /* その点での速度[rpm](±32767rpm、1rpm刻み) */
  uint16_t dt_ms;        /* 前の点からの時間[ms](1〜32767。最初の点は開始から)| SCP_TRAJ_LAST */
} scp_traj_point_t;

enum
{
  SCP_TRAJ_IDLE      = 0, /* 経路なし */
  SCP_TRAJ_WAITING   = 1, /* 開始待ち */
  SCP_TRAJ_RUNNING   = 2,
  SCP_TRAJ_DONE      = 3, /* 最後の点に着いた(位置モードで保持) */
  SCP_TRAJ_UNDERFLOW = 4, /* 最後の点の前に通過点が尽きた(そこで止めて保持) */
  SCP_TRAJ_STOPPED   = 5, /* 別の指令・異常・非常停止で止めた */
};

/* 感触の種類(SCP_MODE_HAPTICの値のbit) */
#define SCP_HAPTIC_FLYWHEEL    0x01u /* 重い円盤につながった感じ(勢いをつけると回り続け、だんだん止まる) */
#define SCP_HAPTIC_SPRING      0x02u /* 中心から回すほど押し戻す */
#define SCP_HAPTIC_DAMPER      0x04u /* 速く回すほど重い */
#define SCP_HAPTIC_CLICK       0x08u /* 1回転をCLICK_N個に区切ってカチカチ止まる */
#define SCP_HAPTIC_MAGNET      0x10u /* 1回転ごとにMAGNET_POSの近くで吸い付く */
#define SCP_HAPTIC_TRANSPARENT 0x20u /* 摩擦を打ち消して軽くする */
#define SCP_HAPTIC_ALL         0x3Fu

typedef struct
{
  uint8_t mode;        /* SCP_MODE_* */
  uint8_t reserved[3];
  float   value;       /* 目標値(単位はモードによる) */
} scp_cmd_t;

/* ---------------------------------------------------------------- 設定値 */
enum
{
  SCP_OP_READ         = 0, /* id の値を読む */
  SCP_OP_WRITE        = 1, /* id に value を書く(RAM。電源を切ると戻る) */
  SCP_OP_SAVE         = 2, /* 全設定をFlashに保存(出力中は不可) */
  SCP_OP_DEFAULTS     = 3, /* 全設定を初期値に戻す(RAM。保存は別途SAVE) */
  SCP_OP_REBOOT       = 4, /* 再起動する(応答を返してから。出力中は不可) */
  SCP_OP_SET_POSITION = 5, /* 今の位置を value[deg] とする(原点合わせ) */
  SCP_OP_SOLO         = 6, /* id = 1: 単独モードにする / 0: 制御基板モードに戻す / 2: 読むだけ。応答の value = 今(1 / 0)。
                            * 変わるときは出力を止める(OFF)。再起動で制御基板モードに戻る。
                            * 例: 基板6を単独モードに = ID 0x315、データ 06 01(DLC 2以上) */
};

enum
{
  SCP_RES_OK        = 0,
  SCP_RES_BAD_ID    = 1, /* その番号の設定値はない */
  SCP_RES_BAD_VALUE = 2, /* 範囲外(応答のvalueは今の値) */
  SCP_RES_BUSY      = 3, /* 出力中なのでできない(OFFにしてから) */
  SCP_RES_FLASH     = 4, /* Flashの書き込みに失敗 */
  SCP_RES_BAD_OP    = 5,
};

/* 応答のflags */
#define SCP_PF_NEED_REBOOT 0x01u /* 再起動で反映される設定が変わっている */
#define SCP_PF_UNSAVED     0x02u /* Flashに保存していない変更がある */

typedef struct
{
  uint8_t op;          /* SCP_OP_* (応答では要求のop) */
  uint8_t id;          /* SCP_P_* */
  uint8_t result;      /* 応答のみ: SCP_RES_* */
  uint8_t flags;       /* 応答のみ: SCP_PF_* */
  float   value;       /* 要求: 書く値 / 応答: 今の値 */
} scp_param_t;

/*
 * 設定値の番号。値はすべてfloatで読み書きする(整数のものも)。
 * [再]: 0x00〜0x0Fは、書いた後にSAVE→REBOOTして反映される(動作中に軸の換算が変わらないように)
 */
enum
{
  /* 基板・モータ [再] */
  SCP_P_BOARD_ID       = 0x00, /* 基板番号 1〜16。使わない: 基板のジャンパ(PA6の電圧)で決まる。読めないときは起動しない */
  SCP_P_MOTOR_TYPE     = 0x01, /* 読むだけ: 基板のスイッチ(PA5 HIGH = BLDC、LOW = BDC)で決まった種類。0 = BLDC、1 = BDC。
                                * 書き込みは今の種類と同じ値だけ受け付ける(何も変わらない) */
  SCP_P_ENC_CPR        = 0x02, /* エンコーダのカウント数 / モータ1回転(4逓倍後) */
  SCP_P_ENC_DIR        = 0x03, /* +1 / -1: モータを正(BLDC 正トルク、BDC 正電圧)で回すとカウントが増えるなら+1 */
  SCP_P_POLE_PAIRS     = 0x04, /* BLDCの極対数 */
  SCP_P_MOTOR_KV       = 0x05, /* BLDCのKV[rpm/V](逆起電力のフィードフォワード。0で使わない) */
  SCP_P_GEAR           = 0x06, /* ギア比 = モータの回転数 / 出力軸の回転数(>0) */
  SCP_P_OUT_DIR        = 0x07, /* +1 / -1: 出力軸の正の向き */
  /* 電流・電圧 */
  SCP_P_CUR_LIMIT      = 0x10, /* 電流の上限[A] */
  SCP_P_CUR_KP         = 0x11, /* 電流ループ P [V/A] */
  SCP_P_CUR_KI         = 0x12, /* 電流ループ I [V/(A·s)] */
  SCP_P_VOLT_MAX       = 0x13, /* 電圧の上限[V](電圧指令・電流ループの出力。電源電圧でも制限される) */
  /* 速度 */
  SCP_P_SPD_KP         = 0x20, /* 速度ループ P [A/rpm] */
  SCP_P_SPD_KI         = 0x21, /* 速度ループ I [A/(rpm·s)] */
  SCP_P_VEL_MAX        = 0x22, /* 速度の上限[rpm](速度指令・位置の移動) */
  SCP_P_ACC_MAX        = 0x23, /* 加速度の上限[rpm/s](速度指令・位置の移動) */
  /* 位置 */
  SCP_P_POS_KP         = 0x30, /* 位置ループ P [rpm/deg] */
  SCP_P_POS_KI         = 0x31, /* 位置ループ I [rpm/(deg·s)] */
  SCP_P_POS_LIMIT_EN   = 0x32, /* 1: ソフトリミット有効 */
  SCP_P_POS_MIN        = 0x33, /* ソフトリミット下限[deg] */
  SCP_P_POS_MAX        = 0x34, /* ソフトリミット上限[deg] */
  /* 通信・安全 */
  SCP_P_CMD_TIMEOUT_MS = 0x40, /* 電圧・電流・速度指令がこの時間来なければOFF。0で無効 */
  SCP_P_STATE_PERIOD_MS= 0x41, /* 状態(0x38n/0x39n)の送信周期[ms]。0で送らない */
  SCP_P_ESTOP_WATCH    = 0x42, /* 1: 制御基板の通知(0x000/0x001: 非常停止・READY・DRIVE)に従う。0: 常に単独モードと同じ */
  /* 突き当て原点出し */
  SCP_P_HOME_CURRENT   = 0x50, /* 壁に押し当てる電流[A](これで止まったら壁とみなす) */
  SCP_P_HOME_OFFSET    = 0x51, /* 壁の位置を何度とするか[deg] */
  /* 感触(出力軸の単位) */
  SCP_P_FLY_INERTIA    = 0x60, /* フライホイールの重さ[A/(rpm/s)]: 1rpm/sで加速させるのに要る電流 */
  SCP_P_FLY_TAU        = 0x61, /* フライホイールが止まっていく時定数[s] */
  SCP_P_SPRING_K       = 0x62, /* バネ[A/deg] */
  SCP_P_DAMPER_C       = 0x63, /* ダンパー[A/rpm] */
  SCP_P_CLICK_N        = 0x64, /* クリックの数 / 1回転 */
  SCP_P_CLICK_A        = 0x65, /* クリックの強さ[A] */
  SCP_P_MAGNET_POS     = 0x66, /* 磁石の位置[deg](1回転ごとに同じ角度にある) */
  SCP_P_MAGNET_A       = 0x67, /* 磁石の強さ[A] */
  SCP_P_MAGNET_W       = 0x68, /* 磁石が効く範囲[deg](この内側で吸い付く) */
  SCP_P_TRANSP_FRIC    = 0x69, /* 透明化で打ち消す摩擦[A] */
  SCP_P_FLY_K          = 0x6A, /* フライホイールと軸のつなぎの強さ[A/rpm] */
  SCP_P_COUNT          = 0x6B  /* Flashに8バイト単位で保存するため奇数にする */
};

/* ---------------------------------------------------------------- 状態 */
typedef struct
{
  float position_deg;  /* 出力軸の位置[deg](起動時の位置が0。SET_POSITIONで変更) */
  float speed_rpm;     /* 出力軸の速度[rpm] */
} scp_state_t;

/* scp_state2_t.mode_flags: 下位3bit = SCP_MODE_*、bit3以上は以下 */
#define SCP_SF_MODE_MASK   0x07u
#define SCP_SF_NO_ORIGIN   0x08u /* 原点が決まっていない(非常停止の後)。位置・経路追従は受け付けない。
                                  * ホーミングかSET_POSITIONで決め直す */
#define SCP_SF_READY       0x10u /* 指令に従える(BLDCのアライメント済み・異常なし・非常停止でもREADYでもない) */
#define SCP_SF_SETTLED     0x20u /* 位置モードで目標に着いている */
#define SCP_SF_NEED_REBOOT 0x40u /* 再起動で反映される設定が変わっている */
#define SCP_SF_FAULT       0x80u /* 異常で止まっている(faultに原因。OFF指令で解除) */

enum
{
  SCP_FAULT_NONE        = 0,
  SCP_FAULT_OVERCURRENT = 1, /* 過電流・ドライバ(DRV8323)の異常・電流センサの異常 */
  SCP_FAULT_ESTOP       = 2, /* 非常停止中(解除されると自動で消える。モードはOFFのまま) */
  SCP_FAULT_ALIGNING    = 3, /* BLDCのアライメント中/待ち(終わると消える) */
  SCP_FAULT_BAD_CONFIG  = 4, /* 設定値がおかしくて動かせない */
  SCP_FAULT_NOT_DRIVE   = 5, /* 制御基板がREADY(DRIVEでない)。DRIVEになると自動で消える。モードはOFFのまま */
};

typedef struct
{
  float    current_a;  /* 電流[A](出力軸の正の向きのトルクで正) */
  uint16_t vbus_10mv;  /* 電源電圧[10mV] */
  uint8_t  mode_flags; /* SCP_MODE_* | SCP_SF_* */
  uint8_t  fault;      /* SCP_FAULT_* */
} scp_state2_t;

typedef struct
{
  uint8_t  traj_state; /* SCP_TRAJ_* */
  uint8_t  queued;     /* たまっている通過点の数(SCP_TRAJ_QUEUEまで) */
  uint8_t  dropped;    /* あふれて捨てた通過点の数(新しい経路で0に戻る。255で止まる) */
  uint8_t  reserved;
  uint32_t time_ms;    /* 経路の開始からの時間[ms] */
} scp_state3_t;

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(scp_traj_point_t) == 8, "scp_traj_point_t");
_Static_assert(sizeof(scp_state3_t) == 8, "scp_state3_t");
_Static_assert(sizeof(scp_cmd_t) == 8, "scp_cmd_t");
_Static_assert(sizeof(scp_param_t) == 8, "scp_param_t");
_Static_assert(sizeof(scp_state_t) == 8, "scp_state_t");
_Static_assert(sizeof(scp_state2_t) == 8, "scp_state2_t");
#endif

#endif /* SERVO_CAN_PROTOCOL_H */
