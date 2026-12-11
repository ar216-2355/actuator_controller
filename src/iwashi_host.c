/*
 * 鰯（iwashi1 モータ基板）のホスト側ライブラリ。説明は iwashi_host.h
 */
#include "iwashi_host.h"
#include <string.h>

/* ================================================================ 設定値の一覧
 * 初期値と範囲は基板の ServoParams.c と同じ（範囲の確認は基板がするので、ここは表示・入力の目安） */
const iw_param_info_t iw_params[] = {
  /* id                    reb int     name               unit           def       min       max */
  { SCP_P_BOARD_ID,        1, 1, 0, "BOARD_ID",        "",            1.0f,     1.0f,     16.0f     },
  { SCP_P_MOTOR_TYPE,      1, 1, 0, "MOTOR_TYPE",      "",            0.0f,     0.0f,     1.0f      },
  { SCP_P_ENC_CPR,         1, 1, 0, "ENC_CPR",         "count/rev",   200.0f,   4.0f,     1.0e6f    },
  { SCP_P_ENC_DIR,         1, 1, 0, "ENC_DIR",         "",            -1.0f,    -1.0f,    1.0f      },
  { SCP_P_POLE_PAIRS,      1, 1, 0, "POLE_PAIRS",      "",            7.0f,     1.0f,     50.0f     },
  { SCP_P_MOTOR_KV,        1, 0, 0, "MOTOR_KV",        "rpm/V",       1000.0f,  0.0f,     100000.0f },
  { SCP_P_GEAR,            1, 0, 0, "GEAR",            "",            1.0f,     0.001f,   100000.0f },
  { SCP_P_OUT_DIR,         1, 1, 0, "OUT_DIR",         "",            1.0f,     -1.0f,    1.0f      },
  { SCP_P_CUR_LIMIT,       0, 0, 0, "CUR_LIMIT",       "A",           3.0f,     0.0f,     15.0f     },
  { SCP_P_CUR_KP,          0, 0, 0, "CUR_KP",          "V/A",         0.12f,    0.0f,     1000.0f   },
  { SCP_P_CUR_KI,          0, 0, 0, "CUR_KI",          "V/(A s)",     120.0f,   0.0f,     1.0e6f    },
  { SCP_P_VOLT_MAX,        0, 0, 0, "VOLT_MAX",        "V",           12.0f,    0.0f,     60.0f     },
  { SCP_P_SPD_KP,          0, 0, 0, "SPD_KP",          "A/rpm",       0.002f,   0.0f,     1000.0f   },
  { SCP_P_SPD_KI,          0, 0, 0, "SPD_KI",          "A/(rpm s)",   0.02f,    0.0f,     1.0e6f    },
  { SCP_P_VEL_MAX,         0, 0, 0, "VEL_MAX",         "rpm",         500.0f,   0.0f,     100000.0f },
  { SCP_P_ACC_MAX,         0, 0, 0, "ACC_MAX",         "rpm/s",       5000.0f,  1.0f,     1.0e7f    },
  { SCP_P_POS_KP,          0, 0, 0, "POS_KP",          "rpm/deg",     3.0f,     0.0f,     1.0e5f    },
  { SCP_P_POS_KI,          0, 0, 0, "POS_KI",          "rpm/(deg s)", 0.0f,     0.0f,     1.0e5f    },
  { SCP_P_POS_LIMIT_EN,    0, 1, 0, "POS_LIMIT_EN",    "",            0.0f,     0.0f,     1.0f      },
  { SCP_P_POS_MIN,         0, 0, 0, "POS_MIN",         "deg",         -360.0f,  -1.0e7f,  1.0e7f    },
  { SCP_P_POS_MAX,         0, 0, 0, "POS_MAX",         "deg",         360.0f,   -1.0e7f,  1.0e7f    },
  { SCP_P_CMD_TIMEOUT_MS,  0, 1, 0, "CMD_TIMEOUT_MS",  "ms",          0.0f,     0.0f,     60000.0f  },
  { SCP_P_STATE_PERIOD_MS, 0, 1, 0, "STATE_PERIOD_MS", "ms",          10.0f,    0.0f,     10000.0f  },
  { SCP_P_ESTOP_WATCH,     0, 1, 0, "ESTOP_WATCH",     "",            1.0f,     0.0f,     1.0f      },
  { SCP_P_HOME_CURRENT,    0, 0, 0, "HOME_CURRENT",    "A",           1.0f,     0.0f,     15.0f     },
  { SCP_P_HOME_OFFSET,     0, 0, 0, "HOME_OFFSET",     "deg",         0.0f,     -1.0e7f,  1.0e7f    },
  { SCP_P_FLY_INERTIA,     0, 0, 0, "FLY_INERTIA",     "A/(rpm/s)",   0.005f,   1.0e-6f,  10.0f     },
  { SCP_P_FLY_TAU,         0, 0, 0, "FLY_TAU",         "s",           5.0f,     0.01f,    1000.0f   },
  { SCP_P_SPRING_K,        0, 0, 0, "SPRING_K",        "A/deg",       0.015f,   0.0f,     100.0f    },
  { SCP_P_DAMPER_C,        0, 0, 0, "DAMPER_C",        "A/rpm",       0.004f,   0.0f,     100.0f    },
  { SCP_P_CLICK_N,         0, 1, 0, "CLICK_N",         "",            12.0f,    1.0f,     360.0f    },
  { SCP_P_CLICK_A,         0, 0, 0, "CLICK_A",         "A",           0.5f,     0.0f,     15.0f     },
  { SCP_P_MAGNET_POS,      0, 0, 0, "MAGNET_POS",      "deg",         0.0f,     -1.0e7f,  1.0e7f    },
  { SCP_P_MAGNET_A,        0, 0, 0, "MAGNET_A",        "A",           0.8f,     0.0f,     15.0f     },
  { SCP_P_MAGNET_W,        0, 0, 0, "MAGNET_W",        "deg",         30.0f,    0.1f,     1.0e5f    },
  { SCP_P_TRANSP_FRIC,     0, 0, 0, "TRANSP_FRIC",     "A",           0.15f,    0.0f,     15.0f     },
  { SCP_P_FLY_K,           0, 0, 0, "FLY_K",           "A/rpm",       0.006f,   0.0f,     10.0f     },
};
const unsigned iw_param_count = sizeof(iw_params) / sizeof(iw_params[0]);

const iw_param_info_t *iw_param_find(uint8_t id)
{
  for (unsigned i = 0; i < iw_param_count; i++)
    if (iw_params[i].id == id) return &iw_params[i];
  return 0;
}

static int lower(int c) { return (c >= 'A' && c <= 'Z') ? c + 32 : c; }

const iw_param_info_t *iw_param_by_name(const char *name)
{
  for (unsigned i = 0; i < iw_param_count; i++) {
    const char *a = iw_params[i].name, *b = name;
    while (*a && lower(*a) == lower(*b)) { a++; b++; }
    if (!*a && !*b) return &iw_params[i];
  }
  return 0;
}

/* ================================================================ 名前 */
const char *iw_mode_name(uint8_t m)
{
  static const char *const n[] = { "OFF", "VOLTAGE", "CURRENT", "SPEED", "POSITION", "HAPTIC", "HOMING", "TRAJ" };
  return m < sizeof(n) / sizeof(n[0]) ? n[m] : "?";
}

const char *iw_fault_name(uint8_t f)
{
  static const char *const n[] = { "NONE", "OVERCURRENT", "ESTOP", "ALIGNING", "BAD_CONFIG", "NOT_DRIVE" };
  return f < sizeof(n) / sizeof(n[0]) ? n[f] : "?";
}

const char *iw_result_name(uint8_t r)
{
  static const char *const n[] = { "OK", "BAD_ID", "BAD_VALUE", "BUSY", "FLASH", "BAD_OP" };
  if (r == IW_RES_TIMEOUT) return "TIMEOUT";
  if (r == IW_RES_PENDING) return "PENDING";
  return r < sizeof(n) / sizeof(n[0]) ? n[r] : "?";
}

const char *iw_traj_name(uint8_t s)
{
  static const char *const n[] = { "IDLE", "WAITING", "RUNNING", "DONE", "UNDERFLOW", "STOPPED" };
  return s < sizeof(n) / sizeof(n[0]) ? n[s] : "?";
}

const char *iw_mode_unit(uint8_t m)
{
  static const char *const n[] = { "", "V", "A", "rpm", "deg", "", "rpm", "ms" };
  return m < sizeof(n) / sizeof(n[0]) ? n[m] : "";
}

/* ================================================================ フレーム */
void iw_enc_cmd(uint8_t out[8], uint8_t mode, float value)
{
  scp_cmd_t c;
  memset(&c, 0, sizeof(c));
  c.mode = mode;
  c.value = value;
  memcpy(out, &c, 8);
}

void iw_enc_param(uint8_t out[8], uint8_t op, uint8_t id, float value)
{
  scp_param_t p;
  memset(&p, 0, sizeof(p));
  p.op = op;
  p.id = id;
  p.value = value;
  memcpy(out, &p, 8);
}

void iw_enc_traj(uint8_t out[8], float position_deg, float speed_rpm, uint16_t dt_ms, int last)
{
  scp_traj_point_t t;
  float s = speed_rpm;                  /* 1 rpm 刻み */
  if (s > 32767.0f) s = 32767.0f;
  if (s < -32767.0f) s = -32767.0f;
  if (dt_ms < 1) dt_ms = 1;
  if (dt_ms > 32767) dt_ms = 32767;
  t.position_deg = position_deg;
  t.speed_rpm = (int16_t)(s < 0 ? s - 0.5f : s + 0.5f);
  t.dt_ms = (uint16_t)(dt_ms | (last ? SCP_TRAJ_LAST : 0));
  memcpy(out, &t, 8);
}

/* ================================================================ 基本 */
int iw_valid_board(int board) { return board >= (int)SCP_BOARD_MIN && board <= (int)SCP_BOARD_MAX; }

void iw_init(iw_bus_t *bus, iw_send_fn send, void *ctx)
{
  memset(bus, 0, sizeof(*bus));
  bus->send = send;
  bus->ctx = ctx;
}

int iw_online(const iw_bus_t *bus, int board, uint32_t now_ms)
{
  if (!iw_valid_board(board)) return 0;
  const iw_board_t *b = &bus->b[board - 1];
  /* 符号付きで比べる: now_ms を取った後に状態が届いた（差が負）ときも「つながっている」 */
  return b->state_count && (int32_t)(now_ms - b->state_ms) < (int32_t)IW_ONLINE_MS;
}

static int send8(iw_bus_t *bus, uint32_t id, const uint8_t *d)
{
  return bus->send ? bus->send(bus->ctx, id, d, 8) : 0;
}

static float rd_f32(const uint8_t *p) { float v; memcpy(&v, p, 4); return v; }

/* 先頭の要求を終える */
static void finish(iw_bus_t *bus, int board, uint8_t result, float value)
{
  iw_board_t *b = &bus->b[board - 1];
  iw_req_t req = b->q[b->qt];
  b->qt = (uint8_t)((b->qt + 1) % IW_QLEN);
  b->tries = 0;
  b->last_req = req;
  b->last_result = result;
  b->last_value = value;
  b->done_count++;
  if (result == IW_RES_TIMEOUT) b->timeouts++;
  else if (result != SCP_RES_OK) b->errors++;
  if (bus->on_reply) bus->on_reply(bus->ctx, bus, board, &req, result, value);
}

int iw_rx(iw_bus_t *bus, uint32_t id, int ext_or_rtr, const uint8_t *d, uint8_t dlc, uint32_t now_ms)
{
  if (ext_or_rtr || id > 0x7FFu || !SCP_IS_SCP_ID(id)) return 0;
  unsigned func = SCP_FUNC_OF(id);
  int board = (int)SCP_BOARD_OF(id);
  if (func < SCP_FUNC_STATE) return 0;              /* ホストが送る向き（ほかのホストの指令など） */
  if (dlc < 8) return 0;
  iw_board_t *b = &bus->b[board - 1];
  bus->rx_frames++;
  b->seen = 1;
  switch (func) {
  case SCP_FUNC_STATE:
    b->position_deg = rd_f32(d);
    b->speed_rpm = rd_f32(d + 4);
    b->state_ms = now_ms;
    b->state_count++;
    break;
  case SCP_FUNC_STATE2:
    b->current_a = rd_f32(d);
    b->vbus_v = (float)(uint16_t)(d[4] | d[5] << 8) * 0.01f;
    b->mode = d[6] & SCP_SF_MODE_MASK;
    b->flags = d[6] & (uint8_t)~SCP_SF_MODE_MASK;
    b->fault = d[7];
    b->state_ms = now_ms;
    /* 経路の状態は IDLE でない間だけ届くので、来なくなったら IDLE */
    if (b->traj_state != SCP_TRAJ_IDLE && (int32_t)(now_ms - b->traj_ms) > (int32_t)IW_ONLINE_MS) b->traj_state = SCP_TRAJ_IDLE;
    break;
  case SCP_FUNC_STATE3:
    b->traj_state = d[0];
    b->traj_queued = d[1];
    b->traj_dropped = d[2];
    memcpy(&b->traj_time_ms, d + 4, 4);
    b->traj_ms = now_ms;
    break;
  case SCP_FUNC_PARAM_REPLY: {
    scp_param_t r;
    memcpy(&r, d, 8);
    b->param_flags = r.flags;
    b->param_flags_known = 1;
    /* READ / WRITE の応答は、ほかのホストの要求に対するものでも値を覚えておく */
    if ((r.op == SCP_OP_READ || r.op == SCP_OP_WRITE) && r.id < SCP_P_COUNT && r.result != SCP_RES_BAD_ID) {
      b->param[r.id] = r.value;
      b->param_known[r.id] = 1;
    }
    if (r.op == SCP_OP_DEFAULTS) memset(b->param_known, 0, sizeof(b->param_known));   /* 全部変わった */
    if (r.op == SCP_OP_SOLO && r.result == SCP_RES_OK) { b->solo = r.value > 0.5f; b->solo_known = 1; }
    if (b->qt != b->qh && b->tries) {
      const iw_req_t *q = &b->q[b->qt];
      int match = q->op == r.op && (q->op == SCP_OP_READ || q->op == SCP_OP_WRITE ? q->id == r.id : 1);
      if (match) finish(bus, board, r.result, r.value);
    }
    break;
  }
  default:
    break;
  }
  return board;
}

void iw_poll(iw_bus_t *bus, uint32_t now_ms)
{
  for (int board = 1; board <= (int)IW_BOARDS; board++) {
    iw_board_t *b = &bus->b[board - 1];
    if (b->qt == b->qh) continue;
    iw_req_t *q = &b->q[b->qt];
    uint32_t tmo = q->op == SCP_OP_SAVE ? IW_SAVE_TIMEOUT : IW_REPLY_TIMEOUT;
    if (b->tries && (int32_t)(now_ms - b->sent_ms) < (int32_t)tmo) continue;     /* 応答待ち */
    if (b->tries >= IW_RETRIES) { finish(bus, board, IW_RES_TIMEOUT, 0.0f); continue; }
    uint8_t d[8];
    iw_enc_param(d, q->op, q->id, q->value);
    if (!send8(bus, SCP_ID(SCP_FUNC_PARAM, board), d)) continue;          /* 送れなかった: 次で */
    b->tries++;
    b->sent_ms = now_ms;
  }
}

/* ================================================================ 指令 */
int iw_command(iw_bus_t *bus, int board, uint8_t mode, float value)
{
  if (!iw_valid_board(board) || mode >= SCP_MODE_COUNT) return 0;
  uint8_t d[8];
  iw_enc_cmd(d, mode, value);
  return send8(bus, SCP_ID(SCP_FUNC_CMD, board), d);
}

int iw_traj_point(iw_bus_t *bus, int board, float position_deg, float speed_rpm, uint16_t dt_ms, int last)
{
  if (!iw_valid_board(board)) return 0;
  uint8_t d[8];
  iw_enc_traj(d, position_deg, speed_rpm, dt_ms, last);
  return send8(bus, SCP_ID(SCP_FUNC_TRAJ, board), d);
}

/* ================================================================ 設定値 */
static int enqueue(iw_bus_t *bus, int board, uint8_t op, uint8_t id, float value)
{
  if (!iw_valid_board(board)) return 0;
  iw_board_t *b = &bus->b[board - 1];
  uint8_t n = (uint8_t)((b->qh + 1) % IW_QLEN);
  if (n == b->qt) return 0;
  b->q[b->qh].op = op;
  b->q[b->qh].id = id;
  b->q[b->qh].value = value;
  b->qh = n;
  return 1;
}

int iw_pending(const iw_bus_t *bus, int board)
{
  if (!iw_valid_board(board)) return 0;
  const iw_board_t *b = &bus->b[board - 1];
  return (int)((b->qh + IW_QLEN - b->qt) % IW_QLEN);
}

void iw_cancel(iw_bus_t *bus, int board)
{
  if (!iw_valid_board(board)) return;
  iw_board_t *b = &bus->b[board - 1];
  b->qt = b->qh;
  b->tries = 0;
}

int iw_param_read(iw_bus_t *bus, int board, uint8_t id)               { return enqueue(bus, board, SCP_OP_READ, id, 0.0f); }
int iw_param_write(iw_bus_t *bus, int board, uint8_t id, float value) { return enqueue(bus, board, SCP_OP_WRITE, id, value); }
int iw_save(iw_bus_t *bus, int board)                                 { return enqueue(bus, board, SCP_OP_SAVE, 0, 0.0f); }
int iw_defaults(iw_bus_t *bus, int board)                             { return enqueue(bus, board, SCP_OP_DEFAULTS, 0, 0.0f); }
int iw_reboot(iw_bus_t *bus, int board)                               { return enqueue(bus, board, SCP_OP_REBOOT, 0, 0.0f); }
int iw_set_position(iw_bus_t *bus, int board, float position_deg)     { return enqueue(bus, board, SCP_OP_SET_POSITION, 0, position_deg); }
int iw_solo(iw_bus_t *bus, int board, int on)                         { return on < 0 || on > 2 ? 0 : enqueue(bus, board, SCP_OP_SOLO, (uint8_t)on, 0.0f); }

int iw_param_read_all(iw_bus_t *bus, int board)
{
  if (!iw_valid_board(board)) return 0;
  if (iw_pending(bus, board) + (int)iw_param_count >= (int)IW_QLEN) return 0;
  for (unsigned i = 0; i < iw_param_count; i++) enqueue(bus, board, SCP_OP_READ, iw_params[i].id, 0.0f);
  return 1;
}
