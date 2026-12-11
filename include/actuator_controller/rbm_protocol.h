/*
 * RoboMaster controller USB protocol, version 3.
 *
 * Shared, unmodified, by
 *   G474_robomas_controller/Core/Inc/rbm_protocol.h      (controller)
 *   H7S78_Robomas_Panel/Core/Inc/rbm_protocol.h          (STM32H7S78-DK panel)
 *   ros2/robomas_bridge/include/robomas_bridge/rbm_protocol.h (ROS 2 bridge)
 * Specification: G474_robomas_controller/docs/protocol_v3.md
 *
 * Frame:  A5 5A | type u8 | len u16 | payload[len] | crc u16
 *   little endian, crc = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type, len and payload.
 *
 * Units (everything the controller exchanges is in SI units of the joint):
 *   position rad, velocity rad/s, acceleration rad/s^2 of the joint (= rotor / gear), current A, time us / ms.
 *   Joint j = 0..15: j 0..7 = CAN1 ESC ID 1..8, j 8..15 = CAN2 ESC ID 1..8.
 *   joint position = dir * rotor_turns * 2pi / gear + offset
 */
#ifndef RBM_PROTOCOL_H
#define RBM_PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RBM_VERSION        3
#define RBM_SOF0           0xA5
#define RBM_SOF1           0x5A
#define RBM_HEADER_SIZE    5        /* SOF0 SOF1 type len(2) */
#define RBM_OVERHEAD       7        /* header + crc */
#define RBM_MAX_PAYLOAD    1024
#define RBM_JOINTS         16
#define RBM_TRAJ_SLOTS     4        /* trajectories that can run at the same time */
#define RBM_TRAJ_QUEUE     64       /* points queued per trajectory */
#define RBM_HOST_TIMEOUT_MS 500     /* no valid frame for this long: host lost (joints stop) */

static inline uint16_t rbm_crc16(uint16_t crc, const uint8_t *p, uint32_t n)
{
  while (n--) {
    crc ^= (uint16_t)(*p++) << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

/* ============================================================================
 * Message types
 * ========================================================================== */
enum {
  /* host -> controller */
  RBM_HELLO        = 0x01,   /* rbm_hello_t: host kind (selects the optional telemetry) */
  RBM_JOINT_CONFIG = 0x02,   /* rbm_joint_config_t */
  RBM_JOINT_GAINS  = 0x03,   /* rbm_joint_gains_t */
  RBM_JOINT_STREAM = 0x04,   /* rbm_stream_hdr_t + rbm_stream_item_t[n]: current / velocity / position target */
  RBM_TRAJ_POINTS  = 0x05,   /* rbm_traj_hdr_t + joints[] + points: position trajectory */
  RBM_TRAJ_CANCEL  = 0x06,   /* rbm_traj_cancel_t */
  RBM_SET_MODE     = 0x07,   /* rbm_mode_hdr_t + rbm_mode_item_t[n]: OFF / HOLD */
  RBM_EMERGENCY    = 0x08,   /* rbm_emergency_t */
  RBM_CAN_SEND     = 0x09,   /* rbm_can_send_t */
  RBM_CAN_CLEAR    = 0x0A,   /* rbm_can_clear_t */
  RBM_LED_PLAY     = 0x0B,   /* uint8_t level[16]: board LEDs 1..16, 0..255 (shown while sent < 300 ms apart) */

  /* controller -> host */
  RBM_STATE        = 0x81,   /* rbm_state_hdr_t + rbm_joint_state_t[n]          every 10 ms */
  RBM_TRAJ_STATUS  = 0x82,   /* rbm_traj_status_t[RBM_TRAJ_SLOTS]               every 10 ms */
  RBM_BUS_STATUS   = 0x83,   /* rbm_bus_status_t                                every 50 ms, panel */
  RBM_CAN_ENTRY    = 0x84,   /* rbm_can_entry_t   ID table (RX + TX)            panel */
  RBM_CAN_FRAME    = 0x85,   /* rbm_can_frame_t   received frames               PC, panel */
  RBM_NACK         = 0x86,   /* rbm_nack_t        a command was (partly) rejected */
};

/* HELLO host kinds */
#define RBM_HOST_PANEL  1   /* + BUS_STATUS, CAN_ENTRY, CAN_FRAME */
#define RBM_HOST_PC     2   /* + CAN_FRAME */

/* joint modes */
enum {
  RBM_MODE_OFF      = 0,    /* no current */
  RBM_MODE_CURRENT  = 1,    /* JOINT_STREAM value [A] */
  RBM_MODE_VELOCITY = 2,    /* JOINT_STREAM value [rad/s] (slew limited by acc_max) */
  RBM_MODE_POSITION = 3,    /* following a trajectory (TRAJ_POINTS), or JOINT_STREAM target [rad]
                               (trapezoidal move with vel_max / acc_max, then held; no stream timeout) */
  RBM_MODE_HOLD     = 4,    /* stop (decelerate with acc_max) and hold the position */
};

/* joint faults (latched; cleared by the next command that sets a mode for the joint) */
enum {
  RBM_FAULT_NONE      = 0,
  RBM_FAULT_OFFLINE   = 1,  /* no ESC feedback for 100 ms */
  RBM_FAULT_FOLLOWING = 2,  /* |position reference - position| > follow_err */
  RBM_FAULT_OVERTEMP  = 3,  /* temperature >= temp_max */
};

/* system state (same values as before) */
enum { RBM_SYS_EMERGENCY = 0, RBM_SYS_READY = 1, RBM_SYS_DRIVE = 2 };

/* rbm_state_hdr_t.flags */
#define RBM_SF_RUNNING        0x01  /* DRIVE */
#define RBM_SF_START_SW       0x02  /* start switch ON */
#define RBM_SF_EMS            0x04  /* EMS input active */
#define RBM_SF_HOST_EMERGENCY 0x08  /* stopped by RBM_EMERGENCY */
#define RBM_SF_NEED_SW_CYCLE  0x10  /* start switch still ON: turn it OFF once to DRIVE */

/* NACK reasons */
enum {
  RBM_NACK_NOT_DRIVE      = 1,  /* motion command outside DRIVE */
  RBM_NACK_NOT_CONFIGURED = 2,  /* joint has no JOINT_CONFIG (or is disabled) */
  RBM_NACK_BAD_JOINT      = 3,  /* joint index out of range / duplicated */
  RBM_NACK_NO_SLOT        = 4,  /* all trajectory slots busy */
  RBM_NACK_QUEUE_FULL     = 5,  /* trajectory queue full: points dropped (detail = first dropped point) */
  RBM_NACK_BAD_TRAJ       = 6,  /* unknown traj_id, joint list mismatch, time not increasing */
  RBM_NACK_JOINT_BUSY     = 7,  /* stream command for a joint that follows a trajectory */
  RBM_NACK_BAD_LENGTH     = 8,  /* payload length does not match */
  RBM_NACK_RESERVED_ID    = 9,  /* CAN_SEND: RoboMaster command ID on CAN1/CAN2 */
  RBM_NACK_FAULT          = 10, /* joint is faulted and the command cannot clear it */
  RBM_NACK_BAD_CONFIG     = 11, /* JOINT_CONFIG: gear must be > 0 */
};

/* trajectory states */
enum {
  RBM_TRAJ_IDLE      = 0,   /* slot unused */
  RBM_TRAJ_WAITING   = 1,   /* start delay */
  RBM_TRAJ_RUNNING   = 2,
  RBM_TRAJ_DONE      = 3,   /* reached the LAST point; joints hold it */
  RBM_TRAJ_UNDERFLOW = 4,   /* ran out of points before LAST; joints stopped and hold */
  RBM_TRAJ_CANCELED  = 5,   /* TRAJ_CANCEL / SET_MODE / all joints taken over by other commands */
  RBM_TRAJ_ABORTED   = 6,   /* DRIVE ended, host lost, emergency or a joint fault */
};

/* CAN frame flags */
#define RBM_CANF_EXT 0x01   /* 29-bit identifier */
#define RBM_CANF_RTR 0x02   /* remote frame */
#define RBM_CANF_TX  0x04   /* rbm_can_entry_t: sent by the controller */

#pragma pack(push, 1)

/* ============================================================================
 * host -> controller payloads
 * ========================================================================== */
typedef struct {
  uint8_t  host;            /* RBM_HOST_* */
  uint8_t  version;         /* RBM_VERSION */
  uint16_t reserved;
} rbm_hello_t;

/* rbm_joint_config_t.flags */
#define RBM_JF_ENABLE     0x01   /* joint is used (otherwise OFF and not reported as configured) */
#define RBM_JF_INVERT     0x02   /* dir = -1 */
#define RBM_JF_LIMITS     0x04   /* pos_min / pos_max are valid */
#define RBM_JF_ZERO_HERE  0x08   /* set offset so that the present position becomes `offset` */

/* motor types */
enum { RBM_MOTOR_AUTO = 0, RBM_MOTOR_M3508 = 1, RBM_MOTOR_M2006 = 2 };

typedef struct {
  uint8_t  joint;
  uint8_t  flags;            /* RBM_JF_* */
  uint8_t  motor;            /* RBM_MOTOR_*; AUTO: C610 is recognised by its missing temperature */
  uint8_t  temp_max;         /* deg C, 0 = no check */
  float    gear;             /* rotor turns per joint turn, > 0 (1 = rotor; built-in gearbox output: M3508
                                3591/187, M2006 36). 0 is rejected (NACK BAD_CONFIG). Before any config: 1.
                                The default gains / acc_max are defined for the rotor and converted to it */
  double   offset;           /* rad */
  float    pos_min, pos_max; /* rad, soft limits (RBM_JF_LIMITS) */
  float    vel_max;          /* rad/s, 0 = type default (no-load maximum) */
  float    acc_max;          /* rad/s^2, stops / velocity slew; 0 = default (rotor: M3508 5761, M2006 10800, / gear) */
  float    cur_max;          /* A, 0 = ESC maximum (C620 20 A, C610 10 A) */
  float    follow_err;       /* rad, 0 = no check */
  uint16_t stream_timeout_ms;/* current / velocity commands; 0 = 100 ms */
  uint16_t reserved;
} rbm_joint_config_t;        /* 48 bytes. Changing motor / gear / invert / offset turns the joint OFF */

typedef struct {
  uint8_t  joint;
  uint8_t  reserved[3];
  float    pos_kp;           /* (rad/s) / rad   = 1/s */
  float    pos_ki;           /* (rad/s) / (rad s) */
  float    pos_kd;           /* (rad/s) / (rad/s), on (v_ref - v) */
  float    pos_i_max;        /* rad/s, limit of the integral term */
  float    vel_ff;           /* velocity feed-forward of the reference (normally 1) */
  float    vel_kp;           /* A / (rad/s) */
  float    vel_ki;           /* A / rad */
  float    vel_kd;           /* A / (rad/s^2), on the measured velocity */
  float    vel_i_max;        /* A, limit of the integral term */
} rbm_joint_gains_t;         /* 40 bytes. Takes effect immediately */

typedef struct { uint8_t n; uint8_t reserved[3]; } rbm_stream_hdr_t;
typedef struct {
  uint8_t  joint;
  uint8_t  mode;             /* RBM_MODE_CURRENT, RBM_MODE_VELOCITY or RBM_MODE_POSITION */
  uint16_t vlim;             /* POSITION: speed limit of the move [0.001 rad/s], 0 = vel_max (otherwise 0) */
  float    value;            /* A, rad/s or rad */
} rbm_stream_item_t;         /* 8 bytes */

/* trajectory: header, then n_joints joint indices, then n_points points.
 * point = t_us (u32, from the trajectory start), then per joint: pos (double, rad), vel (float, rad/s) */
#define RBM_TF_FIRST 0x01    /* new trajectory (joints leave other trajectories / modes) */
#define RBM_TF_LAST  0x02    /* the last point of this packet ends the trajectory */
typedef struct {
  uint16_t traj_id;          /* chosen by the host, unique among running trajectories */
  uint8_t  flags;            /* RBM_TF_* */
  uint8_t  n_joints;         /* 1..16 */
  uint16_t start_delay_ms;   /* FIRST only: start this long after reception */
  uint8_t  n_points;
  uint8_t  reserved;
} rbm_traj_hdr_t;            /* 8 bytes */
#define RBM_TRAJ_POINT_SIZE(nj)  (4u + 12u * (uint32_t)(nj))
#define RBM_TRAJ_PAYLOAD_SIZE(nj, np) \
  ((uint32_t)sizeof(rbm_traj_hdr_t) + (uint32_t)(nj) + (uint32_t)(np) * RBM_TRAJ_POINT_SIZE(nj))

typedef struct { uint16_t traj_id; } rbm_traj_cancel_t;       /* 0xFFFF = all */

typedef struct { uint8_t n; uint8_t reserved[3]; } rbm_mode_hdr_t;
typedef struct { uint8_t joint; uint8_t mode; } rbm_mode_item_t;   /* OFF or HOLD */

typedef struct { uint8_t stop; uint8_t reserved[3]; } rbm_emergency_t;   /* 1 stop, 0 release */

typedef struct {
  uint8_t  bus;              /* 1..3 */
  uint8_t  flags;            /* RBM_CANF_EXT | RBM_CANF_RTR */
  uint8_t  dlc;
  uint8_t  reserved;
  uint32_t id;
  uint8_t  data[8];
} rbm_can_send_t;            /* 16 bytes */

typedef struct { uint8_t bus_mask; uint8_t reserved[3]; } rbm_can_clear_t;   /* bit0 CAN1 .. bit2 CAN3, 0 = all */

/* ============================================================================
 * controller -> host payloads
 * ========================================================================== */
typedef struct {
  uint32_t tick_ms;          /* controller time */
  uint8_t  sys_state;        /* RBM_SYS_* */
  uint8_t  flags;            /* RBM_SF_* */
  uint16_t online_mask;      /* bit j: ESC feedback within 100 ms */
  uint16_t m2006_mask;       /* bit j: motor type in use is M2006 */
  uint16_t configured_mask;  /* bit j: JOINT_CONFIG received with ENABLE */
  uint8_t  n;                /* joint states that follow (online or configured joints) */
  uint8_t  version;          /* RBM_VERSION */
  uint16_t reserved;
} rbm_state_hdr_t;           /* 16 bytes */

typedef struct {
  uint8_t  joint;
  uint8_t  mode;             /* RBM_MODE_* */
  uint8_t  fault;            /* RBM_FAULT_* */
  uint8_t  temp;             /* deg C (0 for C610) */
  double   pos;              /* rad */
  float    vel;              /* rad/s */
  float    cur;              /* A (measured torque current) */
  double   ref_pos;          /* rad, position reference (POSITION / HOLD) */
  float    ref_vel;          /* rad/s, velocity command into the speed loop */
  float    cmd_cur;          /* A, current command sent to the ESC */
} rbm_joint_state_t;         /* 36 bytes */

typedef struct {
  uint16_t traj_id;
  uint8_t  state;            /* RBM_TRAJ_* */
  uint8_t  queued;           /* points waiting */
  uint8_t  free;             /* free queue entries */
  uint8_t  n_joints;         /* joints still following it */
  uint16_t reserved;
  uint32_t t_us;             /* time since the start */
  uint32_t end_us;           /* time of the last queued point */
} rbm_traj_status_t;         /* 16 bytes */

/* CanBusStat.flags */
#define BUSF_EW   0x01        /* error warning */
#define BUSF_EP   0x02        /* error passive */
#define BUSF_BO   0x04        /* bus off */
#define BUSF_LEC(f) (((f) >> 4) & 7)  /* last error in 1 s: 0 none 1 stuff 2 form 3 ack 4 bit1 5 bit0 6 crc */

typedef struct {
  uint8_t  tec, rec, flags;
  uint32_t rx_count;         /* frames received */
  uint32_t tx_count;         /* frames queued for transmission */
  uint32_t rx_lost;          /* RX FIFO overflow / ID table full */
  uint32_t tx_drop;          /* host requests dropped */
} CanBusStat;                /* 19 bytes */

#define CAN_MAX_IDS 64       /* ID table slots (all buses) */

typedef struct {
  CanBusStat bus[3];
  uint8_t    can_n_ids;
} rbm_bus_status_t;

typedef struct {
  uint8_t  slot;             /* 0 .. CAN_MAX_IDS-1, stable until CAN_CLEAR */
  uint8_t  bus;
  uint8_t  flags;            /* RBM_CANF_* */
  uint8_t  dlc;
  uint32_t id;
  uint8_t  data[8];
  uint32_t count;
  uint32_t ts_ms;
} rbm_can_entry_t;           /* 24 bytes */

typedef struct {
  uint8_t  bus;
  uint8_t  flags;            /* RBM_CANF_EXT | RBM_CANF_RTR */
  uint8_t  dlc;
  uint8_t  reserved;
  uint32_t id;
  uint8_t  data[8];
  uint32_t ts_ms;
} rbm_can_frame_t;           /* 20 bytes. RoboMaster feedback (CAN1/2 0x201-0x208) is not forwarded */

typedef struct {
  uint8_t  type;             /* rejected message type */
  uint8_t  reason;           /* RBM_NACK_* */
  uint16_t detail;           /* joint, traj_id or point index */
} rbm_nack_t;

#pragma pack(pop)

#ifdef __cplusplus
}
#endif

#endif /* RBM_PROTOCOL_H */
