#ifndef JOINT_CAN_H
#define JOINT_CAN_H
#define JOINT_CAN_API_VERSION 3U
/* CANopen slave for one joint: CiA 301 (NMT, heartbeat, EMCY, SYNC, SDO
 * expedited + segmented, fixed-mapping PDOs) and the CiA 402 drive profile
 * with PP, PV and HM. The contract is firmware/CANOPEN.md.
 *
 * Pure C without MCU headers: the firmware links it with fdcan_transport.c;
 * the PC unit tests and the host end-to-end tests link it on its own.
 *
 * Per main-loop pass: joint_can_feedback() (at least once per ms; it also
 * advances c->now), joint_can_receive() for every received frame, then
 * joint_can_process() to transmit. Nothing blocks. The drive application
 * is reached only through joint_can_io_t. */
#include <stdbool.h>
#include <stdint.h>
#include "joint_fault.h"

#ifndef JOINT_CAN_NODE_ID
#define JOINT_CAN_NODE_ID 1U
#endif
#if JOINT_CAN_NODE_ID < 1 || JOINT_CAN_NODE_ID > 127
#error "CANopen node ID must be 1..127"
#endif

#define JOINT_CAN_SOFTWARE_VERSION 0x00030000UL /* FWVER 3.0 = 0x1018:03 */
#define JOINT_CAN_DEVICE_TYPE      0x00020192UL /* 0x1000: CiA 402 servo drive */
#define JOINT_CAN_PRODUCT_CODE     0x47320001UL /* 0x1018:02 */
#define JOINT_CAN_TIMEOUT_MS       300U         /* 0x2003 default, 50..1000 */
#define JOINT_CAN_HEARTBEAT_MS     1000U        /* 0x1017 default, 0 or 100..5000 */
#define JOINT_CAN_TEXT_REQUEST_MAX 73U          /* 0x2020 download: one A5 5A request frame */
#define JOINT_CAN_TEXT_REPLY_MAX   4106U        /* 0x2020 upload: one A5 5A reply frame */
#define JOINT_CAN_POSITION_LIMIT_COUNTS 1000000000L /* motor-side position target range */

#define JOINT_CAN_MODE_PP 1
#define JOINT_CAN_MODE_PV 3
#define JOINT_CAN_MODE_HM 6

/* SDO abort codes: CANOPEN.md section 3 plus the segmented-transfer ones. */
#define JOINT_CAN_ABORT_TOGGLE     0x05030000UL
#define JOINT_CAN_ABORT_COMMAND    0x05040001UL
#define JOINT_CAN_ABORT_WRITE_ONLY 0x06010001UL
#define JOINT_CAN_ABORT_READ_ONLY  0x06010002UL
#define JOINT_CAN_ABORT_OBJECT     0x06020000UL
#define JOINT_CAN_ABORT_LENGTH     0x06070010UL
#define JOINT_CAN_ABORT_SUB        0x06090011UL
#define JOINT_CAN_ABORT_VALUE      0x06090030UL
#define JOINT_CAN_ABORT_STATE      0x08000022UL

/* Classical CAN 2.0A only. Received extended / remote frames are ignored. */
typedef struct {
    uint32_t id;        /* 11-bit identifier */
    uint8_t length;     /* 0..8 */
    bool extended, remote;
    uint8_t data[8];
} joint_can_frame_t;

/* Requests from the stack to the drive application. Return true when the
 * request was carried out (the two resets: accepted and about to happen). */
typedef enum {
    JC_DISABLE,       /* power stage off now, leave the closed loop */
    JC_ENABLE,        /* value = mode. Start the closed loop holding the current
                         position (PP/HM) or at speed 0 (PV); calibrate first when
                         needed. Report progress in calibrating/running/enabled/pwm */
    JC_POSITION,      /* value = absolute target, motor counts */
    JC_VELOCITY,      /* value = motor speed, 0.001 rpm (already limited to RMAX) */
    JC_HOLD,          /* hold the current position (halt, switch to PP/HM) */
    JC_HOME,          /* make the current position 0 while the loop keeps running */
    JC_MOTOR,         /* 0x2001: value = motor type 1..4 (MOTOR n) */
    JC_PERFORMANCE,   /* 0x2002: value = 0/1 (PERF n) */
    JC_PROFILE_SPEED, /* 0x6081: value = motor rpm (PVEL), also while running */
    JC_LIMITS,        /* 0x607D: value = min counts, value2 = max counts, PLIM stays on */
    JC_KEEPALIVE,     /* host traffic while the power stage is on (motor watchdog) */
    JC_TIMEOUT,       /* control timeout or bus error in control: latch FLT bit 10, PWM off */
    JC_FAULT_RESET,   /* Fault Reset with FLT != 0: clear if the cause is gone (firmware: MCU reset) */
    JC_NODE_RESET,    /* NMT 129 (firmware: MCU reset; a simulation calls joint_can_init) */
    JC_ARM_STOP       /* NMT stop / pre-operational / reset while swing-arm motion runs */
} joint_can_action_t;

/* Drive state snapshot from the application, motor-side units. The stack
 * converts to CANopen units (0.001 deg, 0.001 deg/s at the output shaft). */
typedef struct {
    int64_t position_counts;        /* actual, 16384 counts per motor turn */
    int32_t position_target_counts; /* position-loop target */
    int32_t speed_mrpm;             /* actual, 0.001 rpm */
    int32_t target_speed_mrpm;      /* ramped speed reference (0x606B, 0x2011:01) */
    int32_t iq_ma, iq_reference_ma;
    int32_t mos_mc, motor_mc;       /* 0.001 degC */
    int32_t limit_min_counts, limit_max_counts;
    uint32_t faults;                /* FLT bits (PROTOCOL.md section 8) */
    uint32_t power_flags;           /* PWR bits */
    uint32_t serial;
    uint32_t can_tec, can_rec;      /* FDCAN error counters (0x2012:01, :02) */
    uint32_t can_bo, can_lost;      /* bus-off count, RX frames lost since boot (0x2012:03, :04) */
    uint16_t gear, motor, bus_mv, speed_limit_rpm, profile_speed_rpm, current_limit_ma;
    joint_fault_snapshot_t fault_snapshot;
    bool confirmed;      /* model confirmed since reset (statusword bit 14) */
    bool ready;          /* a start would be accepted now */
    bool calibrating;    /* electrical calibration running (statusword bit 15) */
    bool calibrated;
    bool running;        /* speed or position closed loop is running */
    bool enabled, pwm;   /* enable request, PWM main output */
    bool reached;        /* position loop settled at its target */
    bool current_limited, limits_enabled, performance;
    bool local_busy;     /* H1/RS485 owns a motion or a queued start */
    bool voltage;        /* bus voltage in range (statusword bit 4) */
    bool warning;        /* statusword bit 7 */
    bool speed_valid, mos_valid, motor_valid;
    bool arm_active;     /* swing-arm motion (ARM.md): every SDO is a keepalive */
} joint_can_feedback_t;

typedef struct {
    void *context;
    /* false = TX FIFO full; the frame stays pending and is retried. */
    bool (*send)(void *context, const joint_can_frame_t *frame);
    bool (*action)(void *context, joint_can_action_t action, int32_t value, int32_t value2);
    /* 0x2020 request frame (bytes as written). true = accepted; the reply
     * later comes back through joint_can_text_reply(). NULL = no channel. */
    bool (*text)(void *context, const uint8_t *frame, uint16_t size);
} joint_can_io_t;

typedef enum {
    JC_NOT_READY = 0,
    JC_SWITCH_ON_DISABLED,
    JC_READY_TO_SWITCH_ON,
    JC_SWITCHED_ON,
    JC_OPERATION_ENABLED,
    JC_QUICK_STOP_ACTIVE,
    JC_FAULT_REACTION_ACTIVE,
    JC_FAULT
} joint_can_state_t;

typedef struct {
    uint32_t cob_id;    /* bit 31 = disabled */
    uint32_t last_ms;
    uint16_t event_ms;  /* 0 = off */
    uint8_t type;       /* 1 = every SYNC, 254/255 = event timer */
    bool pending;
} joint_can_tpdo_t;

/* All fields are internal; tests may read them and set now/feedback. */
typedef struct {
    joint_can_io_t io;
    joint_can_feedback_t feedback;
    uint32_t now;
    uint8_t node, nmt;              /* nmt: 4 stopped, 5 operational, 127 pre-operational */
    bool bootup_pending, resetting;
    uint16_t heartbeat_ms;
    uint32_t last_heartbeat;
    /* CiA 402 */
    joint_can_state_t state;
    uint16_t controlword, timeout_ms;
    int8_t mode, active_mode, homing_method;
    int32_t target_position, target_velocity;   /* 0x607A, 0x60FF */
    int64_t demand_mdeg, buffered_mdeg;         /* PP set-points */
    int32_t velocity_command_mrpm;
    uint32_t last_control, enable_since, homing_since, reset_since;
    bool enabling, enable_blocked, halted, ack, buffered, homing, homing_done, homing_error;
    bool position_limited, velocity_limited, velocity_sent, reached_masked, reset_pending;
    uint32_t faults;                            /* FLT latched in Fault */
    uint16_t error_code;                        /* 0x603F */
    uint32_t last_abort;                        /* 0x2008 */
    /* PDO */
    uint32_t rpdo_cob_id[2];
    joint_can_tpdo_t tpdo[3];
    /* EMCY */
    uint8_t emcy[4][8], emcy_head, emcy_count;
    /* SDO server */
    uint8_t sdo_reply[8], segment_request[8], segment_reply[8];
    bool sdo_reply_pending, segment_valid, transfer_sized;
    uint8_t transfer, toggle;                   /* transfer: 0 idle, 1 download, 2 upload */
    uint16_t transfer_offset, transfer_size;
    uint32_t transfer_activity, segment_time;
    /* 0x2020 text channel */
    uint8_t text_request[JOINT_CAN_TEXT_REQUEST_MAX];
    uint8_t text_reply[JOINT_CAN_TEXT_REPLY_MAX];
    uint16_t text_reply_size;
    bool text_pending;
} joint_can_t;

/* node outside 1..127 falls back to JOINT_CAN_NODE_ID. Queues the boot-up. */
void joint_can_init(joint_can_t *c, const joint_can_io_t *io, uint8_t node, uint32_t now);
void joint_can_feedback(joint_can_t *c, const joint_can_feedback_t *f, uint32_t now);
void joint_can_receive(joint_can_t *c, const joint_can_frame_t *frame);
void joint_can_process(joint_can_t *c);
/* STOP from H1, RS485 or 0x2020 (power already off): back to Switch On Disabled. */
void joint_can_local_stop(joint_can_t *c);
/* Bus-off / RX overflow: a communication fault while CAN drives the motor. */
void joint_can_transport_fault(joint_can_t *c);
/* Reply frame for the pending 0x2020 request. false if none is pending. */
bool joint_can_text_reply(joint_can_t *c, const uint8_t *frame, uint16_t size);
uint16_t joint_can_statusword(const joint_can_t *c);
joint_can_state_t joint_can_state(const joint_can_t *c);
/* Ready to Switch On or above: H1/RS485 motion commands are refused. */
bool joint_can_owns_control(const joint_can_t *c);
#endif
