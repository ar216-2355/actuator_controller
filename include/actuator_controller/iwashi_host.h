/*
 * 鰯（iwashi1 モータ基板）をホスト側から使うためのライブラリ
 *
 * HAL・OS に依存しない C（C99）で、C++ からもそのまま使えます。
 *   - DK パネル     : H7S78_Robomas_Panel/Core/{Inc,Src}/iwashi_host.{h,c}（このフォルダのコピー）
 *   - ROS 2（予定） : ノードのパッケージにコピーし、robomas_bridge の ~/can_rx を iw_rx() に、
 *                     送信関数で ~/can_tx に publish する
 * iwashi1/Core/Inc/App/Comm/ServoCanProtocol.h も必要です（インクルードパスに入れるか、同じ所にコピー）。
 * 3 つとも、コピーするときは中身を変えないこと（基板・DK・ROS 2 で同じものを使う）。
 * プロトコルの説明は iwashi1/docs/can_protocol.md、使い方は iwashi1/host/README.md。
 *
 * ■ 1 本の CAN バス = 1 つの iw_bus_t（基板 1〜16）。バスが複数なら iw_bus_t を複数作る。
 * ■ 時刻はホストのミリ秒（HAL_GetTick() や steady_clock）を now_ms で渡す。32 bit で一周しても大丈夫。
 * ■ 設定値の要求（読む・書く・保存など）は基板ごとのキューに入れ、1 つずつ送って応答を待つ。
 *   応答が来なければ再送し、それでも来なければあきらめる（iw_poll() で進む。定期的に呼ぶこと）。
 * ■ 指令（モードと目標値）と経路の通過点はキューを通さず、すぐ送る。
 * ■ スレッド安全ではない。iw_rx()・iw_poll()・ほかの関数は同じスレッドから呼ぶ。
 */
#ifndef IWASHI_HOST_H
#define IWASHI_HOST_H

#include <stdint.h>
#include "ServoCanProtocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IW_BOARDS          16u   /* 1 本のバスの基板の数（基板番号 1〜16） */
#define IW_QLEN            48u   /* 基板ごとの設定値要求のキュー（全部読む = 37 個が入る大きさ） */
#define IW_REPLY_TIMEOUT   100u  /* 応答を待つ時間 [ms]（SAVE は Flash の消去があるので IW_SAVE_TIMEOUT） */
#define IW_SAVE_TIMEOUT    400u
#define IW_RETRIES         3u    /* 応答がないときに送る回数（最初の 1 回を含む） */
#define IW_ONLINE_MS       300u  /* 状態がこの時間内に来ていれば「つながっている」 */

/* 送信関数: id は 11 bit 標準 ID、dlc は 1〜8。送れたら 1、キューが満杯などで送れなければ 0 を返す。
 * 0 のとき、設定値の要求は次の iw_poll() で送り直す（指令は呼んだ側に 0 を返す） */
typedef int (*iw_send_fn)(void *ctx, uint32_t id, const uint8_t *data, uint8_t dlc);

/* 設定値の要求・応答の結果（応答の result、またはホスト側で決まったもの） */
enum {
  IW_RES_TIMEOUT = 0x80,   /* IW_RETRIES 回送っても応答がなかった */
  IW_RES_PENDING = 0xFF,   /* まだ応答がない */
};

typedef struct {
  uint8_t op;              /* SCP_OP_* */
  uint8_t id;              /* SCP_P_*（READ / WRITE 以外は 0） */
  float   value;
} iw_req_t;

/* 1 枚の基板について分かっていること */
typedef struct {
  /* 状態（0x38n / 0x39n / 0x3Bn） */
  uint8_t  seen;           /* 一度でも何か受け取った */
  uint32_t state_ms;       /* 最後に状態を受け取った時刻（ホスト） */
  uint32_t state_count;    /* 受け取った状態 1（0x38n）の数 */
  float    position_deg;   /* 出力軸 [deg] */
  float    speed_rpm;      /* 出力軸 [rpm] */
  float    current_a;      /* モータ [A] */
  float    vbus_v;         /* 電源電圧 [V] */
  uint8_t  mode;           /* SCP_MODE_* */
  uint8_t  flags;          /* SCP_SF_*（mode_flags の bit3 以上） */
  uint8_t  fault;          /* SCP_FAULT_* */
  uint8_t  traj_state;     /* SCP_TRAJ_*（0x3Bn が IW_ONLINE_MS 来なければ IDLE とみなす） */
  uint8_t  traj_queued, traj_dropped;
  uint32_t traj_time_ms;
  uint32_t traj_ms;        /* 最後に 0x3Bn を受け取った時刻 */

  /* 設定値（応答で分かった値） */
  float    param[SCP_P_COUNT];
  uint8_t  param_known[SCP_P_COUNT];   /* 1: param[] の値は基板から読んだもの */
  uint8_t  param_flags;    /* 最後の応答の SCP_PF_*（未保存・再起動待ち） */
  uint8_t  param_flags_known;
  uint8_t  solo;           /* 単独モード（SCP_OP_SOLO の応答で分かったもの） */
  uint8_t  solo_known;

  /* 最後に終わった設定値の要求 */
  iw_req_t last_req;
  uint8_t  last_result;    /* SCP_RES_* / IW_RES_TIMEOUT */
  float    last_value;     /* 応答の値 */
  uint32_t done_count;     /* 終わった要求の数（変化を見れば終わったことが分かる） */
  uint32_t timeouts;       /* 応答がなかった要求の数 */
  uint32_t errors;         /* result が OK でなかった要求の数 */

  /* 設定値の要求のキュー（ライブラリの中で使う） */
  iw_req_t q[IW_QLEN];
  uint8_t  qh, qt;
  uint8_t  tries;          /* 先頭の要求を送った回数（0 = まだ送っていない） */
  uint32_t sent_ms;
} iw_board_t;

typedef struct iw_bus iw_bus_t;
/* 設定値の要求が終わったときに呼ばれる（省略可）。result は SCP_RES_* か IW_RES_TIMEOUT */
typedef void (*iw_reply_fn)(void *ctx, iw_bus_t *bus, int board, const iw_req_t *req, uint8_t result, float value);

struct iw_bus {
  iw_board_t  b[IW_BOARDS];      /* b[基板番号 - 1] */
  iw_send_fn  send;
  void       *ctx;
  iw_reply_fn on_reply;          /* 省略可（NULL） */
  uint32_t    rx_frames;         /* iw_rx() が受け取った鰯のフレームの数 */
};

/* ---------------------------------------------------------------- 基本 */
void iw_init(iw_bus_t *bus, iw_send_fn send, void *ctx);
/* 受信した CAN フレームを渡す。鰯のフレームなら基板番号（1〜16）、それ以外は 0 を返す。
 * 拡張 ID・リモートフレームは渡さないか、ext_or_rtr = 1 にする */
int  iw_rx(iw_bus_t *bus, uint32_t id, int ext_or_rtr, const uint8_t *data, uint8_t dlc, uint32_t now_ms);
/* 設定値の要求を進める（送る・再送・あきらめる）。1〜10 ms ごとに呼ぶ */
void iw_poll(iw_bus_t *bus, uint32_t now_ms);

static inline iw_board_t *iw_board(iw_bus_t *bus, int board) { return &bus->b[board - 1]; }
int  iw_online(const iw_bus_t *bus, int board, uint32_t now_ms);   /* 状態が IW_ONLINE_MS 以内に来ている */
int  iw_valid_board(int board);                                    /* 1〜16 */

/* ---------------------------------------------------------------- 指令（すぐ送る。送れたら 1） */
int  iw_command(iw_bus_t *bus, int board, uint8_t mode, float value);   /* SCP_MODE_* と目標値 */
static inline int iw_off(iw_bus_t *bus, int board) { return iw_command(bus, board, SCP_MODE_OFF, 0.0f); }  /* 異常の解除も */
/* 経路の通過点（先に iw_command(SCP_MODE_TRAJ, 待ち ms) を送る）。dt_ms は前の点からの時間 1〜32767 */
int  iw_traj_point(iw_bus_t *bus, int board, float position_deg, float speed_rpm, uint16_t dt_ms, int last);

/* ---------------------------------------------------------------- 設定値（キューに入れる。入れば 1） */
int  iw_param_read(iw_bus_t *bus, int board, uint8_t id);
int  iw_param_write(iw_bus_t *bus, int board, uint8_t id, float value);
int  iw_param_read_all(iw_bus_t *bus, int board);       /* 一覧（iw_params[]）の全部を読む */
int  iw_save(iw_bus_t *bus, int board);                 /* Flash に保存（OFF のときだけ） */
int  iw_defaults(iw_bus_t *bus, int board);             /* 全部を初期値に（RAM。続けて iw_param_read_all） */
int  iw_reboot(iw_bus_t *bus, int board);               /* 再起動（OFF のときだけ） */
int  iw_set_position(iw_bus_t *bus, int board, float position_deg);   /* 今の位置を position_deg にする */
/* 単独モード（on = 1: 制御基板の非常停止・READY/DRIVE を無視して指令に従う、0: 制御基板モードに戻す、
 * 2: 読むだけ）。結果は solo / solo_known。変わるときは基板が出力を止める */
int  iw_solo(iw_bus_t *bus, int board, int on);
int  iw_pending(const iw_bus_t *bus, int board);        /* キューに残っている要求の数（送信中を含む） */
void iw_cancel(iw_bus_t *bus, int board);               /* キューを空にする */

/* ---------------------------------------------------------------- 設定値の一覧 */
typedef struct {
  uint8_t     id;          /* SCP_P_* */
  uint8_t     reboot;      /* 1: SAVE → REBOOT で反映 */
  uint8_t     integer;     /* 1: 整数（±1、0/1 も含む） */
  uint8_t     reserved;
  const char *name;        /* "CUR_LIMIT"（ROS 2 のパラメータ名は小文字にして使う想定） */
  const char *unit;        /* "A"、"rpm/deg" など（なければ ""） */
  float       def, min, max;   /* 基板の初期値と範囲（ServoParams.c と同じ） */
} iw_param_info_t;

extern const iw_param_info_t iw_params[];
extern const unsigned        iw_param_count;
const iw_param_info_t *iw_param_find(uint8_t id);        /* なければ NULL */
const iw_param_info_t *iw_param_by_name(const char *name);   /* 大文字・小文字は区別しない */

/* ---------------------------------------------------------------- 名前（ログ・表示用） */
const char *iw_mode_name(uint8_t mode);       /* "OFF" "VOLTAGE" "CURRENT" "SPEED" "POSITION" "HAPTIC" "HOMING" "TRAJ" */
const char *iw_fault_name(uint8_t fault);     /* "NONE" "OVERCURRENT" "ESTOP" "ALIGNING" "BAD_CONFIG" "NOT_DRIVE" */
const char *iw_result_name(uint8_t result);   /* "OK" "BAD_ID" "BAD_VALUE" "BUSY" "FLASH" "BAD_OP" "TIMEOUT" */
const char *iw_traj_name(uint8_t state);      /* "IDLE" "WAITING" "RUNNING" "DONE" "UNDERFLOW" "STOPPED" */
const char *iw_mode_unit(uint8_t mode);       /* 目標値の単位: "V" "A" "rpm" "deg" "" "ms" */

/* ---------------------------------------------------------------- フレームを作るだけ（状態を持たない） */
void iw_enc_cmd(uint8_t out[8], uint8_t mode, float value);
void iw_enc_param(uint8_t out[8], uint8_t op, uint8_t id, float value);
void iw_enc_traj(uint8_t out[8], float position_deg, float speed_rpm, uint16_t dt_ms, int last);

#ifdef __cplusplus
}
#endif

#endif /* IWASHI_HOST_H */
