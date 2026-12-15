/* CANopen CiA 301 slave + CiA 402 drive profile (PP, PV, HM) for one joint.
 * Contract: firmware/CANOPEN.md. Classical CAN 2.0A, standard frames only. */
#include "joint_can.h"
#include <limits.h>
#include <string.h>

#define AB_TOGGLE   JOINT_CAN_ABORT_TOGGLE
#define AB_COMMAND  JOINT_CAN_ABORT_COMMAND
#define AB_READONLY JOINT_CAN_ABORT_READ_ONLY
#define AB_OBJECT   JOINT_CAN_ABORT_OBJECT
#define AB_LENGTH   JOINT_CAN_ABORT_LENGTH
#define AB_SUB      JOINT_CAN_ABORT_SUB
#define AB_VALUE    JOINT_CAN_ABORT_VALUE
#define AB_STATE    JOINT_CAN_ABORT_STATE

#define SOD JC_SWITCH_ON_DISABLED
#define RTSO JC_READY_TO_SWITCH_ON
#define SO JC_SWITCHED_ON
#define OE JC_OPERATION_ENABLED
#define QSA JC_QUICK_STOP_ACTIVE
#define FRA JC_FAULT_REACTION_ACTIVE
#define PP JOINT_CAN_MODE_PP
#define PV JOINT_CAN_MODE_PV
#define HM JOINT_CAN_MODE_HM

/* FLT bits, PROTOCOL.md section 8. */
#define FLT_BREAK       (1UL << 0)
#define FLT_ENCODER     (1UL << 1)
#define FLT_OVERCURRENT (1UL << 2)
#define FLT_CALIBRATION (1UL << 3)
#define FLT_STALL       (1UL << 4)
#define FLT_OVERSPEED   (1UL << 5)
#define FLT_ADC         (1UL << 6)
#define FLT_RESERVED    (1UL << 7)
#define FLT_POWER       (1UL << 8)
#define FLT_TEMPERATURE (1UL << 9)
#define FLT_COMM        (1UL << 10)
#define FLT_LIMIT       (1UL << 11)
#define FLT_CPU         (1UL << 12)
/* PWR bits: bus / 12 V over-voltage. */
#define PWR_OVERVOLT    ((1UL << 2) | (1UL << 4))

#define COB_DISABLED        0x80000000UL
#define ENABLE_TIMEOUT_MS   10000U  /* calibration normally takes about 1 s */
#define HOMING_TIMEOUT_MS   2000U
#define RESET_WINDOW_MS     1000U   /* accepted Fault Reset: MCU reset expected */
#define TRANSFER_TIMEOUT_MS 1000U
#define SEGMENT_RETRY_MS    1000U
#define VELOCITY_WINDOW_MRPM 20000  /* PV target reached, motor side */
#define ZERO_SPEED_MRPM      10000  /* PV speed = 0, motor side */
#define MIN_SPEED_MRPM       10000  /* smaller PV demands run as 0 (SPEED rule) */
#define HOMING_SPEED_MRPM     1000

static const uint16_t tpdo_event_default[3] = {10U, 10U, 100U};
static const uint32_t rpdo_map[2][3] = {
    {0x60400010UL, 0x60600008UL, 0x607A0020UL},
    {0x60400010UL, 0x60FF0020UL, 0UL}};
static const uint32_t tpdo_map[3][3] = {
    {0x60410010UL, 0x60610008UL, 0x60640020UL},
    {0x606C0020UL, 0x20060010UL, 0x20070010UL},
    {0x603F0010UL, 0x20090020UL, 0x200E0010UL}};

/* ------------------------------------------------------------- helpers */

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{ return p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { for (unsigned i = 0; i < 4U; ++i) { p[i] = (uint8_t)(v >> (8U * i)); } }
static int32_t as_i32(uint32_t v) { int32_t r; memcpy(&r, &v, 4); return r; }
static int32_t clamp32(int64_t v) { return v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (int32_t)v; }
static int16_t clamp16(int64_t v) { return v > INT16_MAX ? INT16_MAX : v < INT16_MIN ? INT16_MIN : (int16_t)v; }
static int64_t magnitude(int64_t v) { return v < 0 ? -v : v; }

static bool send(joint_can_t *c, uint32_t id, const uint8_t *data, uint8_t length)
{
    joint_can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = id;
    f.length = length;
    if (length) { memcpy(f.data, data, length); }
    return c->io.send && c->io.send(c->io.context, &f);
}

static bool act(joint_can_t *c, joint_can_action_t action, int32_t value, int32_t value2)
{ return c->io.action && c->io.action(c->io.context, action, value, value2); }

/* --------------------------------------------------------------- units */

/* Motor counts -> 0.001 deg at the output shaft; divide first, no overflow. */
static int64_t counts_to_mdeg(const joint_can_t *c, int64_t counts)
{
    int64_t divisor = (int64_t)c->feedback.gear * 16384;
    if (!divisor) { return 0; }
    int64_t turns = counts / divisor;
    if (turns > INT32_MAX || turns < INT32_MIN) { return (turns < 0 ? INT32_MIN : INT32_MAX) * 360000LL; }
    return turns * 360000 + (counts % divisor) * 360000 / divisor;
}

/* 0.001 deg -> motor counts, rounded. |mdeg| stays below 2^33. */
static int64_t mdeg_to_counts(const joint_can_t *c, int64_t mdeg)
{
    int64_t n = mdeg * 16384 * (int64_t)c->feedback.gear;
    return n >= 0 ? (n + 180000) / 360000 : -((-n + 180000) / 360000);
}

static int32_t to_velocity(const joint_can_t *c, int32_t mrpm)
{ return c->feedback.gear ? clamp32((int64_t)mrpm * 6 / c->feedback.gear) : 0; }

static int32_t actual_position(const joint_can_t *c)
{ return clamp32(counts_to_mdeg(c, c->feedback.position_counts)); }

static int16_t temperature(int32_t mc, bool valid) { return valid ? clamp16(mc / 100) : INT16_MIN; }

/* Motor target range and, when PLIM is on, the soft limits (0x607D). */
static int64_t clamp_target(const joint_can_t *c, int64_t counts, bool *limited)
{
    int64_t lo = -JOINT_CAN_POSITION_LIMIT_COUNTS, hi = JOINT_CAN_POSITION_LIMIT_COUNTS;
    if (c->feedback.limits_enabled) {
        if (c->feedback.limit_min_counts > lo) { lo = c->feedback.limit_min_counts; }
        if (c->feedback.limit_max_counts < hi) { hi = c->feedback.limit_max_counts; }
    }
    *limited = counts < lo || counts > hi;
    return counts < lo ? lo : counts > hi ? hi : counts;
}

/* ------------------------------------------------------- error codes */

static uint16_t error_code(uint32_t faults, uint32_t power)
{
    if (faults & (FLT_BREAK | FLT_OVERCURRENT)) { return 0x2310; }
    if (faults & FLT_POWER) { return (power & PWR_OVERVOLT) ? 0x3210 : 0x3220; }
    if (faults & FLT_TEMPERATURE) { return 0x4210; }
    if (faults & FLT_ENCODER) { return 0x7305; }
    if (faults & FLT_ADC) { return 0x5210; }
    if (faults & FLT_CALIBRATION) { return 0x5530; }
    if (faults & FLT_OVERSPEED) { return 0x8400; }
    if (faults & FLT_STALL) { return 0x8611; }
    if (faults & FLT_LIMIT) { return 0x8612; }
    if (faults & FLT_COMM) { return 0x8130; }
    if (faults & FLT_CPU) { return 0x6010; }
    return faults ? 0x1000 : 0;
}

static uint8_t error_register(uint32_t faults)
{
    uint8_t r = faults ? 0x01U : 0U;
    if (faults & (FLT_BREAK | FLT_OVERCURRENT)) { r |= 0x02U; }
    if (faults & FLT_POWER) { r |= 0x04U; }
    if (faults & FLT_TEMPERATURE) { r |= 0x08U; }
    if (faults & FLT_COMM) { r |= 0x10U; }
    if (faults & (FLT_CALIBRATION | FLT_ADC | FLT_RESERVED | FLT_CPU)) { r |= 0x80U; }
    return r;
}

static void emcy_push(joint_can_t *c, uint16_t code, uint8_t reg, uint32_t faults)
{
    if (c->emcy_count == 4U) { c->emcy_head = (uint8_t)((c->emcy_head + 1U) & 3U); --c->emcy_count; }
    uint8_t *p = c->emcy[(c->emcy_head + c->emcy_count) & 3U];
    memset(p, 0, 8);
    put16(p, code);
    p[2] = reg;
    put32(p + 3, faults);
    ++c->emcy_count;
}

/* -------------------------------------------------------- CiA 402 core */

static bool power_active(const joint_can_t *c) { return c->enabling || c->state == OE; }
static bool fault_state(const joint_can_t *c) { return c->state == FRA || c->state == JC_FAULT; }

static void clear_motion(joint_can_t *c)
{
    c->enabling = false; c->halted = false; c->ack = false; c->buffered = false;
    c->homing = false; c->homing_done = false; c->homing_error = false;
    c->position_limited = false; c->velocity_limited = false; c->velocity_sent = false;
}

static void power_off(joint_can_t *c, joint_can_state_t next)
{
    if (power_active(c)) { (void)act(c, JC_DISABLE, 0, 0); }
    clear_motion(c);
    c->state = next;
}

static void enter_fault(joint_can_t *c, uint32_t faults)
{
    if (power_active(c)) { (void)act(c, JC_DISABLE, 0, 0); }
    clear_motion(c);
    c->reset_pending = false;
    c->faults = faults;
    c->error_code = error_code(faults, c->feedback.power_flags);
    c->state = (c->feedback.pwm || c->feedback.enabled) ? FRA : JC_FAULT;
    emcy_push(c, c->error_code, error_register(faults), faults);
}

static void leave_fault(joint_can_t *c)
{
    c->state = SOD;
    c->faults = 0;
    c->error_code = 0;
    emcy_push(c, 0, 0, 0);
}

static bool move_to(joint_can_t *c, int64_t mdeg)
{
    bool limited;
    int64_t counts = clamp_target(c, mdeg_to_counts(c, mdeg), &limited);
    if (!act(c, JC_POSITION, (int32_t)counts, 0)) { return false; }
    c->reached_masked = true; /* the next feedback reflects the new target */
    return true;
}

static uint32_t apply_velocity(joint_can_t *c)
{
    int64_t mrpm = 0;
    bool limited = false;
    if (!c->halted && c->feedback.gear) {
        int64_t max = (int64_t)c->feedback.speed_limit_rpm * 1000;
        mrpm = (int64_t)c->target_velocity * c->feedback.gear / 6;
        if (mrpm > max) { mrpm = max; limited = true; }
        else if (mrpm < -max) { mrpm = -max; limited = true; }
        if (mrpm && magnitude(mrpm) < MIN_SPEED_MRPM) { mrpm = 0; limited = true; }
    }
    c->velocity_limited = limited;
    if (c->velocity_sent && c->velocity_command_mrpm == mrpm) { return 0; }
    if (!act(c, JC_VELOCITY, (int32_t)mrpm, 0)) { return AB_STATE; }
    c->velocity_command_mrpm = (int32_t)mrpm;
    c->velocity_sent = true;
    return 0;
}

/* A new mode, or a mode change in Operation Enabled, starts from holding
 * the current position (PP/HM) or from speed 0 (PV). */
static uint32_t mode_entry(joint_can_t *c)
{
    c->ack = false; c->buffered = false;
    c->homing = false; c->homing_done = false; c->homing_error = false;
    c->position_limited = false; c->velocity_limited = false;
    if (c->mode == PV) {
        c->target_velocity = 0;
        c->velocity_sent = false;
        uint32_t error = apply_velocity(c);
        if (!error) { c->active_mode = c->mode; }
        return error;
    }
    if (!act(c, JC_HOLD, 0, 0)) { return AB_STATE; }
    c->demand_mdeg = counts_to_mdeg(c, c->feedback.position_counts);
    c->reached_masked = true;
    c->velocity_sent = false;
    c->active_mode = c->mode;
    return 0;
}

static uint32_t set_mode(joint_can_t *c, int8_t mode)
{
    if (mode != PP && mode != PV && mode != HM) { return AB_VALUE; }
    if (mode == c->mode) { return 0; }
    int8_t previous = c->mode;
    c->mode = mode;
    if (c->state == OE) {
        uint32_t error = mode_entry(c);
        if (error) { c->mode = previous; return error; }
    }
    return 0;
}

static void enter_operation(joint_can_t *c)
{
    clear_motion(c);
    c->state = OE;
    c->last_control = c->now; /* one full 0x2003 period after the state shows */
    c->target_velocity = 0;
    c->demand_mdeg = counts_to_mdeg(c, c->feedback.position_counts);
    c->halted = (c->controlword & 0x100U) != 0;
    if (c->active_mode == PV) { c->velocity_command_mrpm = 0; c->velocity_sent = true; }
    if (c->mode != c->active_mode && mode_entry(c)) { c->mode = c->active_mode; }
}

/* PP: bit 4 rising edge. Bit 5 = immediate, bit 6 = relative to the
 * preceding target; otherwise one set-point waits until the target is reached. */
static uint32_t setpoint(joint_can_t *c, uint16_t word)
{
    int64_t target = c->target_position;
    if (word & 0x40U) { target += c->buffered ? c->buffered_mdeg : c->demand_mdeg; }
    bool limited;
    int64_t counts = clamp_target(c, mdeg_to_counts(c, target), &limited);
    if (limited) { target = counts_to_mdeg(c, counts); }
    bool moving = !c->halted && !(c->feedback.reached && !c->reached_masked);
    if ((word & 0x20U) || !moving) {
        if (!c->halted) {
            if (!act(c, JC_POSITION, (int32_t)counts, 0)) { return AB_STATE; }
            c->reached_masked = true;
        }
        c->demand_mdeg = target;
        c->buffered = false;
    } else if (!c->buffered) {
        c->buffered = true;
        c->buffered_mdeg = target;
    } else {
        return 0; /* single set-point buffer is full: ignored */
    }
    c->position_limited = limited;
    c->ack = true;
    return 0;
}

static uint32_t operation_control(joint_can_t *c, uint16_t word, uint16_t rising)
{
    bool halt = (word & 0x100U) != 0;
    if (c->mode == PV) {
        c->halted = halt;
        return apply_velocity(c);
    }
    if (c->mode == HM) {
        c->halted = halt;
        if (halt) { c->homing = false; }
        else if (rising & 0x10U) {
            c->homing = true; c->homing_done = false; c->homing_error = false;
            c->homing_since = c->now;
        } else if (!(word & 0x10U)) { c->homing = false; }
        return 0;
    }
    uint32_t error = 0;
    if (halt != c->halted) {
        if (halt ? !act(c, JC_HOLD, 0, 0) : !move_to(c, c->demand_mdeg)) { error = AB_STATE; }
        else { c->halted = halt; }
    }
    if (!error && (rising & 0x10U)) { error = setpoint(c, word); }
    if (!(word & 0x10U)) { c->ack = false; }
    return error;
}

static uint32_t start_enable(joint_can_t *c)
{
    if (!c->feedback.ready || c->feedback.local_busy) { return AB_STATE; }
    if (!act(c, JC_ENABLE, c->mode, 0)) { return AB_STATE; }
    c->enabling = true;
    c->enable_since = c->now;
    c->active_mode = c->mode;
    return 0;
}

static uint32_t fault_reset(joint_can_t *c)
{
    if (!c->feedback.faults) { leave_fault(c); return 0; }
    if (!act(c, JC_FAULT_RESET, 0, 0)) { return AB_STATE; }
    leave_fault(c);
    c->reset_pending = true;
    c->reset_since = c->now;
    return 0;
}

/* Disable Voltage or Quick Stop: never asks for a higher state. */
static bool lower_command(uint16_t word) { return !(word & 2U) || !(word & 4U); }

static uint32_t control_word(joint_can_t *c, uint16_t word)
{
    uint16_t rising = (uint16_t)(word & ~c->controlword);
    c->controlword = word;
    c->last_control = c->now;
    if ((word & 0xFU) != 0xFU) { c->enable_blocked = false; }
    if (c->reset_pending) { return lower_command(word) ? 0 : AB_STATE; }
    if (c->state == JC_FAULT && (rising & 0x80U)) { return fault_reset(c); }
    if (fault_state(c) || c->state == JC_NOT_READY) { return lower_command(word) ? 0 : AB_STATE; }
    if (!(word & 2U)) { /* Disable Voltage */
        if (c->state != SOD) { power_off(c, SOD); }
        return 0;
    }
    if (!(word & 4U)) { /* Quick Stop, option 0: power stage off, then Switch On Disabled */
        if (c->state == OE) { power_off(c, QSA); }
        else if (c->state != SOD && c->state != QSA) { power_off(c, SOD); }
        return 0;
    }
    if ((word & 7U) == 6U) { /* Shutdown */
        if (c->state == SOD) {
            if (!c->feedback.confirmed || c->feedback.local_busy) { return AB_STATE; }
            c->state = RTSO;
        } else if (c->state == SO || c->state == OE) {
            power_off(c, RTSO);
        } else if (c->state == QSA) {
            return AB_STATE;
        }
        return 0;
    }
    if ((word & 0xFU) == 7U) { /* Switch On / Disable Operation */
        if (c->state == RTSO) { c->state = SO; }
        else if (c->state == SO || c->state == OE) { if (power_active(c)) { power_off(c, SO); } }
        else { return AB_STATE; }
        return 0;
    }
    /* Enable Operation; from Ready to Switch On it first switches on. */
    if (c->state == SOD || c->state == QSA) { return AB_STATE; }
    if (c->state == RTSO) { c->state = SO; }
    if (c->state == SO) {
        if (c->enabling) { return 0; }
        /* After the enable timeout, Enable Operation must follow another
         * control word (e.g. 0x07): a steady 0x0F does not restart it. */
        return c->enable_blocked ? AB_STATE : start_enable(c);
    }
    return operation_control(c, word, rising);
}

/* Every control word (RPDO or SDO) restarts the 0x2003 timer and feeds the
 * motor watchdog while CAN drives the power stage. */
static uint32_t control(joint_can_t *c, uint16_t word)
{
    uint32_t error = control_word(c, word);
    if (power_active(c)) { (void)act(c, JC_KEEPALIVE, 0, 0); }
    return error;
}

/* Called with fresh feedback in Operation Enabled. */
static void operate(joint_can_t *c)
{
    const joint_can_feedback_t *f = &c->feedback;
    if (c->mode == PP && c->buffered && !c->halted && f->reached && !c->reached_masked &&
        move_to(c, c->buffered_mdeg)) {
        c->demand_mdeg = c->buffered_mdeg;
        c->buffered = false;
    }
    if (c->mode == HM && c->homing && magnitude(f->speed_mrpm) < HOMING_SPEED_MRPM) {
        c->homing = false;
        if (act(c, JC_HOME, 0, 0)) {
            c->homing_done = true;
            c->demand_mdeg = 0;
            c->reached_masked = true;
        } else {
            c->homing_error = true;
        }
    }
}

void joint_can_feedback(joint_can_t *c, const joint_can_feedback_t *f, uint32_t now)
{
    c->feedback = *f;
    c->now = now;
    c->reached_masked = false;
    if (c->resetting) { return; }
    if (c->reset_pending && (!f->faults || now - c->reset_since >= RESET_WINDOW_MS)) { c->reset_pending = false; }
    if (f->faults && !c->reset_pending) {
        if (fault_state(c)) { c->faults |= f->faults; }
        else { enter_fault(c, f->faults); }
    }
    bool off = !f->pwm && !f->enabled;
    switch (c->state) {
    case FRA:
        if (off) { c->state = JC_FAULT; }
        break;
    case QSA:
        if (off) { c->state = SOD; }
        break;
    case SO:
        if (c->enabling && f->running && f->enabled && f->pwm) { enter_operation(c); }
        break;
    case OE:
        /* The loop stopped without a fault (e.g. a local STOP raced the
         * frame): make sure the application has let go as well. */
        if (!f->running || !f->enabled || !f->pwm) { power_off(c, SOD); }
        else { operate(c); }
        break;
    default:
        break;
    }
}

uint16_t joint_can_statusword(const joint_can_t *c)
{
    static const uint16_t base[] = {0x0000, 0x0040, 0x0021, 0x0023, 0x0027, 0x0007, 0x000F, 0x0008};
    const joint_can_feedback_t *f = &c->feedback;
    uint16_t s = (uint16_t)(base[c->state] | 0x0200U); /* bit 9 remote */
    if (f->voltage) { s |= 0x0010U; }
    if (f->warning) { s |= 0x0080U; }
    if (c->state == OE) {
        bool reached = f->reached && !c->reached_masked;
        if (c->mode == PP) {
            if (reached && !c->buffered) { s |= 0x0400U; }
            if (c->ack || c->buffered) { s |= 0x1000U; }
            if (c->position_limited) { s |= 0x0800U; }
        } else if (c->mode == PV) {
            if (magnitude((int64_t)f->speed_mrpm - c->velocity_command_mrpm) <= VELOCITY_WINDOW_MRPM) { s |= 0x0400U; }
            if (c->velocity_limited) { s |= 0x0800U; }
        } else if (!c->homing) {
            s |= 0x0400U;
            if (c->homing_done) { s |= 0x1000U; }
            if (c->homing_error) { s |= 0x2000U; }
        }
    }
    if (c->mode == PV && magnitude(f->speed_mrpm) <= ZERO_SPEED_MRPM) { s |= 0x1000U; }
    if (c->mode == PP && (f->faults & FLT_STALL)) { s |= 0x2000U; }
    if (f->current_limited) { s |= 0x0800U; }
    if (f->confirmed) { s |= 0x4000U; }
    if (f->calibrating) { s |= 0x8000U; }
    return s;
}

/* ------------------------------------------------------ object dictionary */

static uint32_t position_demand(const joint_can_t *c)
{
    const joint_can_feedback_t *f = &c->feedback;
    if (f->running && c->mode != PV) { return (uint32_t)clamp32(counts_to_mdeg(c, f->position_target_counts)); }
    return (uint32_t)actual_position(c);
}

static uint32_t output_speed(const joint_can_t *c, uint16_t rpm)
{ return c->feedback.gear ? (uint32_t)rpm * 6000U / c->feedback.gear : 0U; }

static uint32_t od_record(const joint_can_t *c, uint16_t index, uint8_t sub, uint32_t *value, uint8_t *size, bool *found)
{
    const joint_can_feedback_t *f = &c->feedback;
    *found = true;
    switch (index) {
    case 0x1018:
        if (sub > 4U) { return AB_SUB; }
        if (!sub) { *size = 1; *value = 4; }
        else if (sub == 2U) { *value = JOINT_CAN_PRODUCT_CODE; }
        else if (sub == 3U) { *value = JOINT_CAN_SOFTWARE_VERSION; }
        else if (sub == 4U) { *value = f->serial; }
        return 0; /* :01 vendor 0, no CiA vendor ID claimed */
    case 0x1400: case 0x1401:
        if (sub > 2U) { return AB_SUB; }
        if (sub == 1U) { *value = c->rpdo_cob_id[index & 1U]; }
        else { *size = 1; *value = sub ? 255U : 2U; }
        return 0;
    case 0x1600: case 0x1601: {
        unsigned count = index == 0x1600 ? 3U : 2U;
        if (sub > count) { return AB_SUB; }
        if (!sub) { *size = 1; *value = count; } else { *value = rpdo_map[index & 1U][sub - 1U]; }
        return 0;
    }
    case 0x1800: case 0x1801: case 0x1802: {
        const joint_can_tpdo_t *t = &c->tpdo[index - 0x1800U];
        switch (sub) {
        case 0: *size = 1; *value = 5; break;
        case 1: *value = t->cob_id; break;
        case 2: *size = 1; *value = t->type; break;
        case 3: *size = 2; *value = 0; break; /* inhibit time: none */
        case 5: *size = 2; *value = t->event_ms; break;
        default: return AB_SUB;
        }
        return 0;
    }
    case 0x1A00: case 0x1A01: case 0x1A02:
        if (sub > 3U) { return AB_SUB; }
        if (!sub) { *size = 1; *value = 3; } else { *value = tpdo_map[index - 0x1A00U][sub - 1U]; }
        return 0;
    case 0x2010: {
        const joint_fault_snapshot_t *s = &f->fault_snapshot;
        const uint32_t v[12] = {11U, s->faults, s->mode, (uint32_t)s->speed_mrpm, (uint32_t)s->target_mrpm,
            (uint32_t)s->iq_ma, (uint32_t)s->iq_reference_ma, (uint32_t)s->u_ma, (uint32_t)s->v_ma,
            (uint32_t)s->w_ma, s->bus_mv, s->calibration_reason};
        if (sub > 11U) { return AB_SUB; }
        *value = v[sub];
        if (!sub) { *size = 1; }
        return 0;
    }
    case 0x2011: {
        const uint32_t v[5] = {4U, (uint32_t)f->target_speed_mrpm, (uint32_t)f->iq_reference_ma,
            f->current_limit_ma, f->speed_valid ? 1U : 0U};
        if (sub > 4U) { return AB_SUB; }
        *value = v[sub];
        if (!sub) { *size = 1; }
        return 0;
    }
    case 0x2012: {
        const uint32_t v[5] = {4U, f->can_tec, f->can_rec, f->can_bo, f->can_lost};
        if (sub > 4U) { return AB_SUB; }
        *value = v[sub];
        if (!sub) { *size = 1; }
        return 0;
    }
    case 0x607D:
        if (sub > 2U) { return AB_SUB; }
        if (!sub) { *size = 1; *value = 2; }
        else { *value = (uint32_t)clamp32(counts_to_mdeg(c, sub == 1U ? f->limit_min_counts : f->limit_max_counts)); }
        return 0;
    case 0x608F: case 0x6091: case 0x6092:
        if (sub > 2U) { return AB_SUB; }
        if (!sub) { *size = 1; *value = 2; }
        else if (sub == 2U) { *value = 1; }
        else { *value = index == 0x608F ? 16384U : index == 0x6091 ? f->gear : 360000U; }
        return 0;
    default:
        *found = false;
        return 0;
    }
}

static uint32_t od_read(const joint_can_t *c, uint16_t index, uint8_t sub, uint32_t *value, uint8_t *size)
{
    const joint_can_feedback_t *f = &c->feedback;
    bool found;
    *size = 4;
    *value = 0;
    uint32_t error = od_record(c, index, sub, value, size, &found);
    if (found) { return error; }
    switch (index) {
    case 0x1000: *value = JOINT_CAN_DEVICE_TYPE; break;
    case 0x1001: *size = 1; *value = error_register(fault_state(c) ? c->faults : 0U); break;
    case 0x1005: *value = 0x80; break;
    case 0x1017: *size = 2; *value = c->heartbeat_ms; break;
    case 0x2000: *size = 1; *value = c->node; break;
    case 0x2001: *size = 1; *value = f->motor; break;
    case 0x2002: *size = 1; *value = f->performance ? 1U : 0U; break;
    case 0x2003: *size = 2; *value = c->timeout_ms; break;
    case 0x2006: *size = 2; *value = (uint16_t)clamp16(f->iq_ma); break;
    case 0x2007: *size = 2; *value = f->bus_mv; break;
    case 0x2008: *value = c->last_abort; break;
    case 0x2009: *value = f->faults; break;
    case 0x200A: *size = 2; *value = f->gear; break;
    case 0x200B:
        *size = 2;
        *value = (f->confirmed ? 1U : 0U) | (f->ready ? 2U : 0U) | (f->running ? 4U : 0U) |
            (f->enabled ? 8U : 0U) | (f->pwm ? 16U : 0U) | (f->local_busy ? 32U : 0U) |
            (f->calibrated ? 64U : 0U);
        break;
    case 0x200C: *value = f->power_flags; break;
    case 0x200D: *size = 2; *value = f->speed_limit_rpm; break;
    case 0x200E: *size = 2; *value = (uint16_t)temperature(f->mos_mc, f->mos_valid); break;
    case 0x200F: *size = 2; *value = (uint16_t)temperature(f->motor_mc, f->motor_valid); break;
    case 0x2021: *size = 1; *value = c->io.text ? 1U : 0U; break;
    case 0x603F: *size = 2; *value = c->error_code; break;
    case 0x6040: *size = 2; *value = c->controlword; break;
    case 0x6041: *size = 2; *value = joint_can_statusword(c); break;
    case 0x605A: *size = 2; *value = 0; break; /* quick stop option 0: disable drive */
    case 0x6060: case 0x6061: *size = 1; *value = (uint8_t)c->mode; break;
    case 0x6062: *value = position_demand(c); break;
    case 0x6064: *value = (uint32_t)actual_position(c); break;
    case 0x606B: *value = (uint32_t)(f->running ? to_velocity(c, f->target_speed_mrpm) : 0); break;
    case 0x606C: *value = (uint32_t)to_velocity(c, f->speed_mrpm); break;
    case 0x6079: *value = f->bus_mv; break;
    case 0x607A: *value = (uint32_t)c->target_position; break;
    case 0x607F: *value = output_speed(c, f->speed_limit_rpm); break;
    case 0x6081: *value = output_speed(c, f->profile_speed_rpm); break;
    case 0x6098: *size = 1; *value = (uint8_t)c->homing_method; break;
    case 0x60FF: *value = (uint32_t)c->target_velocity; break;
    case 0x6502: *value = 0x25; break; /* PP, PV, HM */
    default: return AB_OBJECT;
    }
    return sub ? AB_SUB : 0;
}

static bool writable(uint16_t index, uint8_t sub)
{
    switch (index) {
    case 0x1017: case 0x2001: case 0x2002: case 0x2003: case 0x6040: case 0x6060:
    case 0x607A: case 0x6081: case 0x6098: case 0x60FF:
        return true;
    case 0x1400: case 0x1401:
        return sub == 1U;
    case 0x1800: case 0x1801: case 0x1802:
        return sub == 1U || sub == 2U || sub == 5U;
    case 0x607D:
        return sub == 1U || sub == 2U;
    default:
        return false;
    }
}

/* Only bit 31 (and bit 30 for a TPDO) may differ from the fixed COB-ID. */
static bool cob_id_valid(uint32_t value, uint32_t id) { return (value & 0x3FFFFFFFUL) == id; }

static uint32_t write_tpdo(joint_can_t *c, unsigned n, uint8_t sub, uint32_t value)
{
    joint_can_tpdo_t *t = &c->tpdo[n];
    uint32_t id = 0x180U + 0x100U * n + c->node;
    if (sub == 1U) {
        if (!cob_id_valid(value, id)) { return AB_VALUE; }
        bool enabling = (t->cob_id & COB_DISABLED) && !(value & COB_DISABLED);
        t->cob_id = (value & COB_DISABLED) | id;
        t->pending = false;
        if (enabling) { t->last_ms = c->now; }
    } else if (sub == 2U) {
        if (value != 1U && value != 254U && value != 255U) { return AB_VALUE; }
        t->type = (uint8_t)value;
        t->pending = false;
        t->last_ms = c->now;
    } else {
        t->event_ms = (uint16_t)value;
        t->last_ms = c->now;
    }
    return 0;
}

static uint32_t write_limit(joint_can_t *c, uint8_t sub, int32_t mdeg)
{
    joint_can_feedback_t *f = &c->feedback;
    if ((c->state != SOD && c->state != RTSO && c->state != SO) || c->enabling ||
        f->local_busy || !f->limits_enabled) { return AB_STATE; }
    int64_t counts = mdeg_to_counts(c, mdeg);
    int64_t lo = sub == 1U ? counts : f->limit_min_counts;
    int64_t hi = sub == 2U ? counts : f->limit_max_counts;
    if (lo < -JOINT_CAN_POSITION_LIMIT_COUNTS || hi > JOINT_CAN_POSITION_LIMIT_COUNTS || lo >= hi) { return AB_VALUE; }
    if (!act(c, JC_LIMITS, (int32_t)lo, (int32_t)hi)) { return AB_VALUE; }
    f->limit_min_counts = (int32_t)lo;
    f->limit_max_counts = (int32_t)hi;
    return 0;
}

static uint32_t write_profile_velocity(joint_can_t *c, uint32_t value)
{
    joint_can_feedback_t *f = &c->feedback;
    if (!f->gear || !value) { return AB_VALUE; }
    uint64_t rpm = ((uint64_t)value * f->gear + 5999U) / 6000U;
    if (rpm > f->speed_limit_rpm) { return AB_VALUE; }
    if (rpm == f->profile_speed_rpm) { return 0; }
    if (!act(c, JC_PROFILE_SPEED, (int32_t)rpm, 0)) { return AB_STATE; }
    f->profile_speed_rpm = (uint16_t)rpm;
    return 0;
}

/* size 0 = not indicated by the client: the object's own size. */
static uint32_t od_write(joint_can_t *c, uint16_t index, uint8_t sub, uint32_t value, uint8_t size)
{
    joint_can_feedback_t *f = &c->feedback;
    uint32_t old;
    uint8_t wanted;
    uint32_t error = od_read(c, index, sub, &old, &wanted);
    if (error) { return error; }
    if (!writable(index, sub)) { return AB_READONLY; }
    if (!size) { size = wanted; }
    if (size != wanted) { return AB_LENGTH; }
    if (size < 4U) { value &= (1UL << (8U * size)) - 1U; }
    switch (index) {
    case 0x1017:
        if (value && (value < 100U || value > 5000U)) { return AB_VALUE; }
        c->heartbeat_ms = (uint16_t)value;
        c->last_heartbeat = c->now;
        return 0;
    case 0x1400: case 0x1401: {
        uint32_t id = 0x200U + 0x100U * (index & 1U) + c->node;
        if (!cob_id_valid(value, id)) { return AB_VALUE; }
        c->rpdo_cob_id[index & 1U] = (value & COB_DISABLED) | id;
        return 0;
    }
    case 0x1800: case 0x1801: case 0x1802:
        return write_tpdo(c, index - 0x1800U, sub, value);
    case 0x2001:
        if (value < 1U || value > 4U) { return AB_VALUE; }
        if (c->state != SOD || f->local_busy || !act(c, JC_MOTOR, (int32_t)value, 0)) { return AB_STATE; }
        f->motor = (uint16_t)value;
        f->confirmed = true;
        c->target_position = 0;
        c->target_velocity = 0;
        return 0;
    case 0x2002:
        if (value > 1U) { return AB_VALUE; }
        if (c->state != SOD || f->local_busy || !act(c, JC_PERFORMANCE, (int32_t)value, 0)) { return AB_STATE; }
        f->performance = value != 0;
        return 0;
    case 0x2003:
        if (value < 50U || value > 1000U) { return AB_VALUE; }
        c->timeout_ms = (uint16_t)value;
        return 0;
    case 0x6040:
        return control(c, (uint16_t)value);
    case 0x6060:
        return set_mode(c, (int8_t)(uint8_t)value);
    case 0x607A:
        c->target_position = as_i32(value);
        return 0;
    case 0x607D:
        return write_limit(c, sub, as_i32(value));
    case 0x6081:
        return write_profile_velocity(c, value);
    case 0x6098:
        if ((int8_t)(uint8_t)value != 35 && (int8_t)(uint8_t)value != 37) { return AB_VALUE; }
        c->homing_method = (int8_t)(uint8_t)value;
        return 0;
    case 0x60FF:
        c->target_velocity = as_i32(value);
        return (c->state == OE && c->mode == PV) ? apply_velocity(c) : 0;
    default:
        return AB_READONLY;
    }
}

/* ------------------------------------------------------------ SDO server */

static void sdo_send(joint_can_t *c, const uint8_t reply[8])
{
    memcpy(c->sdo_reply, reply, 8);
    c->sdo_reply_pending = true;
    /* The boot-up must stay the first frame; otherwise answer at once. */
    if (!c->bootup_pending && send(c, 0x580U + c->node, reply, 8)) { c->sdo_reply_pending = false; }
}

static void sdo_abort(joint_can_t *c, uint16_t index, uint8_t sub, uint32_t code)
{
    uint8_t reply[8] = {0x80};
    put16(reply + 1, index);
    reply[3] = sub;
    put32(reply + 4, code);
    c->last_abort = code;
    c->transfer = 0;
    c->segment_valid = false;
    sdo_send(c, reply);
}

static uint32_t text_download(joint_can_t *c, uint8_t command, uint32_t size)
{
    if (command & 2U) { return AB_LENGTH; } /* a request frame never fits in 4 bytes */
    if ((command & 1U) && (size < 11U || size > JOINT_CAN_TEXT_REQUEST_MAX)) { return AB_LENGTH; }
    if (c->text_pending) { return AB_STATE; }
    c->transfer = 1;
    c->toggle = 0;
    c->transfer_offset = 0;
    c->transfer_sized = (command & 1U) != 0;
    c->transfer_size = c->transfer_sized ? (uint16_t)size : JOINT_CAN_TEXT_REQUEST_MAX;
    c->transfer_activity = c->now;
    c->text_reply_size = 0;
    return 0;
}

static uint32_t text_upload(joint_can_t *c, uint8_t reply[8])
{
    if (c->text_pending || !c->text_reply_size) { return AB_STATE; }
    c->transfer = 2;
    c->toggle = 0;
    c->transfer_offset = 0;
    c->transfer_size = c->text_reply_size;
    c->transfer_activity = c->now;
    reply[0] = 0x41;
    put32(reply + 4, c->text_reply_size);
    return 0;
}

/* Download / upload segments; only the 0x2020 domain is segmented. */
static void segment(joint_can_t *c, const uint8_t *p)
{
    uint8_t reply[8] = {0}, command = p[0], toggle = (uint8_t)(command & 0x10U);
    if (c->segment_valid && !memcmp(p, c->segment_request, 8) && c->now - c->segment_time < SEGMENT_RETRY_MS) {
        sdo_send(c, c->segment_reply); /* the answer was lost: repeat it, never re-execute */
        return;
    }
    uint32_t error = 0;
    if (c->transfer == 1U && (command >> 5) == 0U) {
        uint16_t n = (uint16_t)(7U - ((command >> 1) & 7U));
        if (toggle != c->toggle) { error = AB_TOGGLE; }
        else if (c->transfer_offset + n > c->transfer_size) { error = AB_LENGTH; }
        else {
            memcpy(c->text_request + c->transfer_offset, p + 1, n);
            c->transfer_offset = (uint16_t)(c->transfer_offset + n);
            reply[0] = (uint8_t)(0x20U | toggle);
            if (command & 1U) {
                c->transfer = 0;
                if ((c->transfer_sized && c->transfer_offset != c->transfer_size) || c->transfer_offset < 11U) {
                    error = AB_LENGTH;
                } else if (!c->io.text(c->io.context, c->text_request, c->transfer_offset)) {
                    error = AB_STATE;
                } else {
                    c->text_pending = true;
                    c->text_reply_size = 0;
                }
            }
        }
    } else if (c->transfer == 2U && (command >> 5) == 3U) {
        if (toggle != c->toggle) { error = AB_TOGGLE; }
        else {
            uint16_t remaining = (uint16_t)(c->transfer_size - c->transfer_offset);
            uint16_t n = remaining > 7U ? 7U : remaining;
            reply[0] = (uint8_t)(toggle | ((7U - n) << 1) | (remaining <= 7U ? 1U : 0U));
            memcpy(reply + 1, c->text_reply + c->transfer_offset, n);
            c->transfer_offset = (uint16_t)(c->transfer_offset + n);
            if (remaining <= 7U) { c->transfer = 0; }
        }
    } else {
        error = AB_COMMAND;
    }
    if (error) { sdo_abort(c, 0x2020, 0, error); return; }
    c->toggle ^= 0x10U;
    c->transfer_activity = c->now;
    memcpy(c->segment_request, p, 8);
    memcpy(c->segment_reply, reply, 8);
    c->segment_valid = true;
    c->segment_time = c->now;
    sdo_send(c, reply);
}

static void sdo(joint_can_t *c, const uint8_t *p)
{
    uint8_t command = p[0], ccs = (uint8_t)(command >> 5), reply[8] = {0}, size = 0;
    uint16_t index = get16(p + 1);
    uint8_t sub = p[3];
    uint32_t value = 0, error;
    /* While the power stage calibrates, any request proves the host alive. */
    if (c->enabling || c->feedback.arm_active) { (void)act(c, JC_KEEPALIVE, 0, 0); }
    if (ccs == 4U) { c->transfer = 0; c->segment_valid = false; return; } /* client abort */
    if (ccs == 0U || ccs == 3U) { segment(c, p); return; }
    c->segment_valid = false;
    c->transfer = 0; /* a new initiate ends any transfer */
    memcpy(reply + 1, p + 1, 3);
    if (index == 0x2020 && c->io.text && (ccs == 1U || ccs == 2U)) {
        if (sub) { error = AB_SUB; }
        else if (ccs == 1U) { error = text_download(c, command, get32(p + 4)); reply[0] = 0x60; }
        else { error = text_upload(c, reply); }
    } else if (ccs == 1U) {
        if (!(command & 2U)) { /* other objects: expedited only */
            error = od_read(c, index, sub, &value, &size);
            if (!error) { error = AB_COMMAND; }
        } else {
            size = (command & 1U) ? (uint8_t)(4U - ((command >> 2) & 3U)) : 0U;
            error = od_write(c, index, sub, get32(p + 4), size);
            reply[0] = 0x60;
        }
    } else if (ccs == 2U) {
        error = od_read(c, index, sub, &value, &size);
        reply[0] = (uint8_t)(0x43U | ((4U - size) << 2));
        put32(reply + 4, value);
    } else {
        error = AB_COMMAND; /* block transfer is not supported */
    }
    if (error) { sdo_abort(c, index, sub, error); return; }
    sdo_send(c, reply);
}

/* ------------------------------------------------- NMT, SYNC and PDO */

static void reset_communication(joint_can_t *c)
{
    c->heartbeat_ms = JOINT_CAN_HEARTBEAT_MS;
    c->rpdo_cob_id[0] = 0x200U + c->node;
    c->rpdo_cob_id[1] = 0x300U + c->node;
    for (unsigned i = 0; i < 3U; ++i) {
        joint_can_tpdo_t *t = &c->tpdo[i];
        t->cob_id = 0x180U + 0x100U * i + c->node;
        t->type = 255;
        t->event_ms = tpdo_event_default[i];
        t->last_ms = c->now;
        t->pending = false;
    }
    c->transfer = 0;
    c->segment_valid = false;
    c->sdo_reply_pending = false;
    c->nmt = 127;
    c->bootup_pending = true;
    c->last_heartbeat = c->now;
}

static void nmt_stop_drive(joint_can_t *c)
{
    if (c->enabling || c->state == SO || c->state == OE || c->state == QSA) { power_off(c, SOD); }
    /* Local motion (0x2020 swing arm, or a start still queued) stops too. */
    if (c->feedback.arm_active || c->feedback.local_busy) { (void)act(c, JC_ARM_STOP, 0, 0); }
}

static void leave_operational(joint_can_t *c, uint8_t state)
{
    nmt_stop_drive(c);
    c->nmt = state;
    for (unsigned i = 0; i < 3U; ++i) { c->tpdo[i].pending = false; }
}

static void nmt(joint_can_t *c, const joint_can_frame_t *f)
{
    if (f->length != 2U || (f->data[1] && f->data[1] != c->node)) { return; }
    switch (f->data[0]) {
    case 1:
        if (c->nmt != 5U) {
            c->nmt = 5;
            for (unsigned i = 0; i < 3U; ++i) { /* event PDOs report at once */
                c->tpdo[i].pending = c->tpdo[i].type != 1U;
                c->tpdo[i].last_ms = c->now;
            }
        }
        break;
    case 2:
        leave_operational(c, 4);
        c->transfer = 0;
        c->segment_valid = false;
        c->sdo_reply_pending = false;
        break;
    case 128:
        leave_operational(c, 127);
        break;
    case 129:
        nmt_stop_drive(c);
        /* Set first: a simulation may call joint_can_init() from the action. */
        c->resetting = true;
        if (!act(c, JC_NODE_RESET, 0, 0)) { c->resetting = false; }
        break;
    case 130:
        nmt_stop_drive(c);
        reset_communication(c);
        break;
    default:
        break;
    }
}

static void rpdo(joint_can_t *c, unsigned n, const joint_can_frame_t *f)
{
    if ((c->rpdo_cob_id[n] & COB_DISABLED) || f->length != (n ? 6U : 7U)) { return; }
    uint16_t word = get16(f->data);
    if (n == 0U) {
        (void)set_mode(c, (int8_t)f->data[2]);
        c->target_position = as_i32(get32(f->data + 3));
        (void)control(c, word);
    } else {
        c->target_velocity = as_i32(get32(f->data + 2));
        (void)control(c, word);
        if (c->state == OE && c->mode == PV) { (void)apply_velocity(c); }
    }
}

static uint8_t tpdo_data(const joint_can_t *c, unsigned n, uint8_t d[8])
{
    const joint_can_feedback_t *f = &c->feedback;
    memset(d, 0, 8);
    if (n == 0U) {
        put16(d, joint_can_statusword(c));
        d[2] = (uint8_t)c->mode;
        put32(d + 3, (uint32_t)actual_position(c));
        return 7;
    }
    if (n == 1U) {
        put32(d, (uint32_t)to_velocity(c, f->speed_mrpm));
        put16(d + 4, (uint16_t)clamp16(f->iq_ma));
        put16(d + 6, f->bus_mv);
        return 8;
    }
    put16(d, c->error_code);
    put32(d + 2, f->faults);
    put16(d + 6, (uint16_t)temperature(f->mos_mc, f->mos_valid));
    return 8;
}

/* ---------------------------------------------------------------- public */

void joint_can_init(joint_can_t *c, const joint_can_io_t *io, uint8_t node, uint32_t now)
{
    memset(c, 0, sizeof(*c));
    c->io = *io;
    c->node = (node >= 1U && node <= 127U) ? node : (uint8_t)JOINT_CAN_NODE_ID;
    c->now = now;
    c->state = SOD;
    c->mode = PP;
    c->active_mode = PP;
    c->homing_method = 37;
    c->timeout_ms = JOINT_CAN_TIMEOUT_MS;
    reset_communication(c);
}

void joint_can_receive(joint_can_t *c, const joint_can_frame_t *f)
{
    if (c->resetting || f->extended || f->remote || f->length > 8U || f->id > 0x7FFU) { return; }
    if (f->id == 0U) { nmt(c, f); return; }
    if (c->nmt == 4U) { return; } /* stopped: NMT only */
    if (f->id == 0x80U) {
        if (c->nmt == 5U && f->length <= 1U) {
            for (unsigned i = 0; i < 3U; ++i) {
                if (c->tpdo[i].type == 1U && !(c->tpdo[i].cob_id & COB_DISABLED)) { c->tpdo[i].pending = true; }
            }
        }
        return;
    }
    if (f->id == 0x600U + c->node) {
        if (f->length == 8U) { sdo(c, f->data); }
        return;
    }
    if (c->nmt != 5U) { return; }
    if (f->id == 0x200U + c->node) { rpdo(c, 0, f); }
    else if (f->id == 0x300U + c->node) { rpdo(c, 1, f); }
}

static void timers(joint_can_t *c)
{
    if (c->state == OE && c->now - c->last_control >= c->timeout_ms) {
        (void)act(c, JC_TIMEOUT, 0, 0);
        enter_fault(c, c->feedback.faults | FLT_COMM);
    }
    if (c->enabling && c->now - c->enable_since >= ENABLE_TIMEOUT_MS) {
        power_off(c, SO);
        c->enable_blocked = true;
    }
    if (c->homing && c->now - c->homing_since >= HOMING_TIMEOUT_MS) { c->homing = false; c->homing_error = true; }
    if (c->transfer && c->now - c->transfer_activity >= TRANSFER_TIMEOUT_MS) { c->transfer = 0; }
}

void joint_can_process(joint_can_t *c)
{
    if (c->resetting) { return; }
    timers(c);
    if (c->bootup_pending) {
        uint8_t zero = 0;
        if (!send(c, 0x700U + c->node, &zero, 1)) { return; }
        c->bootup_pending = false;
        c->last_heartbeat = c->now;
    }
    if (c->sdo_reply_pending) {
        if (!send(c, 0x580U + c->node, c->sdo_reply, 8)) { return; }
        c->sdo_reply_pending = false;
    }
    while (c->emcy_count && c->nmt != 4U) { /* no EMCY in Stopped */
        if (!send(c, 0x80U + c->node, c->emcy[c->emcy_head], 8)) { return; }
        c->emcy_head = (uint8_t)((c->emcy_head + 1U) & 3U);
        --c->emcy_count;
    }
    if (c->heartbeat_ms && c->now - c->last_heartbeat >= c->heartbeat_ms) {
        uint8_t state = c->nmt;
        if (!send(c, 0x700U + c->node, &state, 1)) { return; }
        c->last_heartbeat = c->now;
    }
    if (c->nmt != 5U) { return; }
    for (unsigned i = 0; i < 3U; ++i) {
        joint_can_tpdo_t *t = &c->tpdo[i];
        if (t->cob_id & COB_DISABLED) { t->pending = false; continue; }
        if (t->type != 1U && t->event_ms && c->now - t->last_ms >= t->event_ms) {
            t->pending = true;
            t->last_ms = c->now;
        }
        if (t->pending) {
            uint8_t data[8];
            uint8_t length = tpdo_data(c, i, data);
            if (!send(c, t->cob_id & 0x7FFU, data, length)) { return; }
            t->pending = false;
        }
    }
}

void joint_can_local_stop(joint_can_t *c)
{
    if (c->state == RTSO || c->state == SO || c->state == OE || c->state == QSA) {
        clear_motion(c);
        c->state = SOD;
    }
}

void joint_can_transport_fault(joint_can_t *c)
{
    if (!power_active(c)) { return; }
    (void)act(c, JC_TIMEOUT, 0, 0);
    enter_fault(c, c->feedback.faults | FLT_COMM);
}

bool joint_can_text_reply(joint_can_t *c, const uint8_t *frame, uint16_t size)
{
    if (!c->text_pending || !size || size > JOINT_CAN_TEXT_REPLY_MAX) { return false; }
    memcpy(c->text_reply, frame, size);
    c->text_reply_size = size;
    c->text_pending = false;
    return true;
}

joint_can_state_t joint_can_state(const joint_can_t *c) { return c->state; }

bool joint_can_owns_control(const joint_can_t *c)
{ return c->state == RTSO || c->state == SO || c->state == OE || c->state == QSA; }
