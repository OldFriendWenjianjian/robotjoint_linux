/* CANopen / CiA 402 stack (joint_can.c) against firmware/CANOPEN.md.
 * The mock records every transmitted frame and every drive request; the
 * 0x2020 channel runs through the real RS485 codec and command parser the
 * way main.c does. Node 5 catches hard-coded node IDs. */
#include "test.h"
#include "joint_can.h"
#include "joint_command.h"
#include "joint_rs485.h"
#include <string.h>

#define N 5U
#define LOG_MAX 512U

#define SOD  JC_SWITCH_ON_DISABLED
#define RTSO JC_READY_TO_SWITCH_ON
#define SO   JC_SWITCHED_ON
#define OE   JC_OPERATION_ENABLED
#define QSA  JC_QUICK_STOP_ACTIVE
#define FRA  JC_FAULT_REACTION_ACTIVE
#define FLT  JC_FAULT

#define AB_TOGGLE   JOINT_CAN_ABORT_TOGGLE
#define AB_COMMAND  JOINT_CAN_ABORT_COMMAND
#define AB_READONLY JOINT_CAN_ABORT_READ_ONLY
#define AB_OBJECT   JOINT_CAN_ABORT_OBJECT
#define AB_LENGTH   JOINT_CAN_ABORT_LENGTH
#define AB_SUB      JOINT_CAN_ABORT_SUB
#define AB_VALUE    JOINT_CAN_ABORT_VALUE
#define AB_STATE    JOINT_CAN_ABORT_STATE
#define NO_REPLY    0xFFFFFFFFUL

/* One output turn with gear 10 = 163840 counts = 360000 mdeg. */
#define GEAR 10U

typedef struct {
    joint_can_t can;
    joint_can_feedback_t fb;
    uint32_t now;
    joint_can_frame_t sent[LOG_MAX];
    unsigned sent_count;
    joint_can_action_t action[LOG_MAX];
    int32_t value[LOG_MAX], value2[LOG_MAX];
    unsigned action_count;
    uint32_t refuse; /* bit per joint_can_action_t */
    bool tx_blocked, text_refuse;
    bool reinit_on_reset; /* NMT 129 as a simulation does it */
    unsigned text_calls;
    joint_rs485_t text;
} rig_t;

static rig_t R;

/* ------------------------------------------------------------- mock */

static bool mock_send(void *context, const joint_can_frame_t *frame)
{
    rig_t *r = context;
    if (r->tx_blocked) { return false; }
    if (r->sent_count < LOG_MAX) { r->sent[r->sent_count++] = *frame; }
    return true;
}

static bool mock_action(void *context, joint_can_action_t action, int32_t value, int32_t value2)
{
    rig_t *r = context;
    if (r->action_count < LOG_MAX) {
        r->action[r->action_count] = action;
        r->value[r->action_count] = value;
        r->value2[r->action_count] = value2;
        ++r->action_count;
    }
    if ((r->refuse & (1UL << action)) != 0U) { return false; }
    if (action == JC_NODE_RESET && r->reinit_on_reset) {
        const joint_can_io_t io = r->can.io;
        joint_can_init(&r->can, &io, r->can.node, r->now);
    }
    return true;
}

/* main.c can_text_request(): the bytes go through the RS485 decoder. */
static bool mock_text(void *context, const uint8_t *frame, uint16_t size)
{
    rig_t *r = context;
    ++r->text_calls;
    if (r->text_refuse || r->text.ready || r->text.collecting) { return false; }
    r->text.rx_size = 0;
    r->text.tx_size = 0;
    for (uint16_t i = 0; i < size; ++i) { joint_rs485_receive(&r->text, frame[i], r->now); }
    return r->text.ready;
}

/* main.c command loop for SOURCE_CAN_TEXT: parse, refuse motion, answer. */
static void app_service(void)
{
    char line[RS485_COMMAND_MAX + 1U];
    if (!joint_rs485_command(&R.text, line)) { return; }
    joint_command_t command = joint_command_parse(line);
    const char *reply = joint_command_can_text_error(command.type);
    if (!reply) { reply = command.type == CMD_PING ? "OK PING\r\n" : "OK\r\n"; }
    for (const char *p = reply; *p; ++p) { joint_rs485_putc(&R.text, (uint8_t)*p); }
    joint_rs485_finish(&R.text);
    CHECK(joint_can_text_reply(&R.can, R.text.tx, R.text.tx_size));
    R.text.tx_size = 0;
}

/* ---------------------------------------------------------- helpers */

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void put32(uint8_t *p, uint32_t v)
{
    for (unsigned i = 0; i < 4U; ++i) { p[i] = (uint8_t)(v >> (8U * i)); }
}

static void clear_log(void) { R.sent_count = 0; R.action_count = 0; }
static void feed(void) { joint_can_feedback(&R.can, &R.fb, R.now); }
static void process(void) { joint_can_process(&R.can); }

/* Main-loop cadence: fresh feedback and one process pass per millisecond. */
static void advance(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; ++i) {
        ++R.now;
        feed();
        process();
    }
}

static void rig_start(void)
{
    memset(&R, 0, sizeof(R));
    R.fb.gear = GEAR;
    R.fb.bus_mv = 24000;
    R.fb.speed_limit_rpm = 3000;
    R.fb.profile_speed_rpm = 1000;
    R.fb.serial = 0x12345678UL;
    R.fb.ready = true;
    R.fb.calibrated = true;
    R.fb.voltage = true;
    R.fb.mos_mc = 35400;
    R.fb.mos_valid = true;
    R.fb.motor_mc = -5000;
    R.fb.motor_valid = true;
    R.now = 1000;
    const joint_can_io_t io = {&R, mock_send, mock_action, mock_text};
    joint_rs485_init(&R.text, N);
    joint_can_init(&R.can, &io, N, R.now);
    feed();
}

/* Booted, pre-operational, empty logs. */
static void rig_init(void)
{
    rig_start();
    process();
    clear_log();
}

static void rx(uint32_t id, uint8_t length, const uint8_t *data)
{
    joint_can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = id;
    f.length = length;
    if (length) { memcpy(f.data, data, length); }
    joint_can_receive(&R.can, &f);
}

static void nmt(uint8_t command, uint8_t node)
{
    const uint8_t d[2] = {command, node};
    rx(0, 2, d);
    process();
}

static unsigned count_sent(uint32_t id)
{
    unsigned n = 0;
    for (unsigned i = 0; i < R.sent_count; ++i) { n += R.sent[i].id == id; }
    return n;
}

static const joint_can_frame_t *last_sent(uint32_t id)
{
    for (unsigned i = R.sent_count; i-- > 0U;) {
        if (R.sent[i].id == id) { return &R.sent[i]; }
    }
    return NULL;
}

static unsigned count_action(joint_can_action_t a)
{
    unsigned n = 0;
    for (unsigned i = 0; i < R.action_count; ++i) { n += R.action[i] == a; }
    return n;
}

static int32_t last_value(joint_can_action_t a)
{
    for (unsigned i = R.action_count; i-- > 0U;) {
        if (R.action[i] == a) { return R.value[i]; }
    }
    return -0x7FFFFFFF;
}

static int32_t last_value2(joint_can_action_t a)
{
    for (unsigned i = R.action_count; i-- > 0U;) {
        if (R.action[i] == a) { return R.value2[i]; }
    }
    return -0x7FFFFFFF;
}

/* One SDO request; the reply sent during this exchange, if any. */
static bool sdo_exchange(const uint8_t request[8], uint8_t reply[8])
{
    unsigned before = R.sent_count;
    rx(0x600U + N, 8, request);
    process();
    for (unsigned i = before; i < R.sent_count; ++i) {
        if (R.sent[i].id == 0x580U + N) {
            CHECK_EQ(R.sent[i].length, 8);
            memcpy(reply, R.sent[i].data, 8);
            return true;
        }
    }
    return false;
}

/* Expedited download with the size indicated; 0 or the abort code. */
static uint32_t sdo_write(uint16_t index, uint8_t sub, uint32_t value, uint8_t size)
{
    uint8_t request[8] = {(uint8_t)(0x23U | ((4U - size) << 2)), (uint8_t)index, (uint8_t)(index >> 8), sub};
    uint8_t reply[8];
    put32(request + 4, value);
    if (!sdo_exchange(request, reply)) { return NO_REPLY; }
    CHECK_EQ(get16(reply + 1), index);
    CHECK_EQ(reply[3], sub);
    if (reply[0] == 0x80U) { return get32(reply + 4); }
    CHECK_EQ(reply[0], 0x60);
    return 0;
}

/* Expedited upload; 0 or the abort code. */
static uint32_t sdo_read(uint16_t index, uint8_t sub, uint32_t *value, unsigned *size)
{
    const uint8_t request[8] = {0x40, (uint8_t)index, (uint8_t)(index >> 8), sub};
    uint8_t reply[8];
    if (!sdo_exchange(request, reply)) { return NO_REPLY; }
    CHECK_EQ(get16(reply + 1), index);
    CHECK_EQ(reply[3], sub);
    if (reply[0] == 0x80U) { return get32(reply + 4); }
    CHECK_EQ(reply[0] & 0xF3U, 0x43);
    *size = 4U - ((reply[0] >> 2) & 3U);
    *value = get32(reply + 4);
    return 0;
}

static uint32_t rd_line(int line, uint16_t index, uint8_t sub, unsigned size)
{
    uint32_t value = 0;
    unsigned got = 0;
    uint32_t error = sdo_read(index, sub, &value, &got);
    ++g_test_checks;
    if (error || got != size) {
        ++g_test_failures;
        fprintf(stderr, "%s:%d: read %04X:%02X abort %08lX size %u, expected size %u\n",
                __FILE__, line, index, sub, (unsigned long)error, got, size);
    }
    return value;
}
#define RD(index, sub, size) rd_line(__LINE__, (index), (sub), (size))

static uint32_t rd_error(uint16_t index, uint8_t sub)
{
    uint32_t value;
    unsigned size;
    return sdo_read(index, sub, &value, &size);
}

static uint32_t cw(uint16_t word) { return sdo_write(0x6040, 0, word, 2); }
static uint16_t sw(void) { return joint_can_statusword(&R.can); }
static joint_can_state_t st(void) { return joint_can_state(&R.can); }

static void confirm(void)
{
    CHECK_EQ(sdo_write(0x2001, 0, 1, 1), 0);
    R.fb.motor = 1;
    R.fb.confirmed = true;
    feed();
}

static void motor_on(void)
{
    R.fb.calibrating = false;
    R.fb.running = R.fb.enabled = R.fb.pwm = true;
    feed();
}

static void motor_off(void)
{
    R.fb.calibrating = false;
    R.fb.running = R.fb.enabled = R.fb.pwm = false;
    feed();
}

/* Model confirmed, Shutdown, Switch On, Enable Operation, loop running. */
static void enable(int8_t mode)
{
    if (!R.fb.confirmed) { confirm(); }
    CHECK_EQ(sdo_write(0x6060, 0, (uint8_t)mode, 1), 0);
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(cw(0x07), 0);
    CHECK_EQ(cw(0x0F), 0);
    CHECK_EQ(count_action(JC_ENABLE), 1);
    CHECK_EQ(last_value(JC_ENABLE), mode);
    R.fb.reached = true;
    motor_on();
    CHECK_EQ(st(), OE);
    clear_log();
}

/* A 0x2020 request frame (A5 5A, type 1, sequence 7). */
static uint16_t text_frame(uint8_t *out, uint8_t node, const char *text)
{
    uint16_t n = (uint16_t)strlen(text);
    out[0] = 0xA5; out[1] = 0x5A; out[2] = node; out[3] = 1;
    out[4] = 7; out[5] = 0;
    out[6] = (uint8_t)n; out[7] = (uint8_t)(n >> 8);
    memcpy(out + 8, text, n);
    uint16_t crc = joint_rs485_crc(out + 2, (uint16_t)(n + 6U));
    out[8 + n] = (uint8_t)crc;
    out[9 + n] = (uint8_t)(crc >> 8);
    return (uint16_t)(n + 10U);
}

/* Segmented download to 0x2020; 0 or the abort code. */
static uint32_t text_write(const uint8_t *data, uint16_t size, bool sized)
{
    uint8_t request[8] = {sized ? 0x21U : 0x20U, 0x20, 0x20, 0}, reply[8];
    put32(request + 4, sized ? size : 0U);
    if (!sdo_exchange(request, reply)) { return NO_REPLY; }
    if (reply[0] == 0x80U) { return get32(reply + 4); }
    CHECK_EQ(reply[0], 0x60);
    uint8_t toggle = 0;
    for (uint16_t offset = 0; offset < size;) {
        uint16_t left = (uint16_t)(size - offset);
        uint16_t n = left > 7U ? 7U : left;
        bool last = offset + n == size;
        memset(request, 0, 8);
        request[0] = (uint8_t)(toggle | ((7U - n) << 1) | (last ? 1U : 0U));
        memcpy(request + 1, data + offset, n);
        if (!sdo_exchange(request, reply)) { return NO_REPLY; }
        if (reply[0] == 0x80U) { return get32(reply + 4); }
        CHECK_EQ(reply[0], 0x20U | toggle);
        toggle ^= 0x10U;
        offset = (uint16_t)(offset + n);
    }
    return 0;
}

/* Segmented upload from 0x2020; 0 or the abort code. */
static uint32_t text_read(uint8_t *out, uint16_t *size)
{
    uint8_t request[8] = {0x40, 0x20, 0x20, 0}, reply[8];
    if (!sdo_exchange(request, reply)) { return NO_REPLY; }
    if (reply[0] == 0x80U) { return get32(reply + 4); }
    CHECK_EQ(reply[0], 0x41);
    uint32_t total = get32(reply + 4);
    uint16_t got = 0;
    uint8_t toggle = 0;
    for (unsigned guard = 0; guard < 1000U; ++guard) {
        memset(request, 0, 8);
        request[0] = (uint8_t)(0x60U | toggle);
        if (!sdo_exchange(request, reply)) { return NO_REPLY; }
        if (reply[0] == 0x80U) { return get32(reply + 4); }
        CHECK_EQ(reply[0] & 0xF0U, toggle);
        unsigned n = 7U - ((reply[0] >> 1) & 7U);
        memcpy(out + got, reply + 1, n);
        got = (uint16_t)(got + n);
        toggle ^= 0x10U;
        if (reply[0] & 1U) { break; }
    }
    CHECK_EQ(got, total);
    *size = got;
    return 0;
}

/* Read the reply frame and check it carries `text` for node N. */
static void check_text_reply(const char *text)
{
    static uint8_t out[JOINT_CAN_TEXT_REPLY_MAX];
    uint16_t size = 0;
    CHECK_EQ(text_read(out, &size), 0);
    uint16_t n = (uint16_t)strlen(text);
    CHECK_EQ(size, n + 10U);
    CHECK_EQ(out[0], 0xA5); CHECK_EQ(out[1], 0x5A);
    CHECK_EQ(out[2], N); CHECK_EQ(out[3], 2);
    CHECK_EQ(get16(out + 4), 7);
    CHECK_EQ(get16(out + 6), n);
    CHECK(memcmp(out + 8, text, n) == 0);
    CHECK_EQ(get16(out + 8 + n), joint_rs485_crc(out + 2, (uint16_t)(n + 6U)));
}

static void text_command(const char *command, const char *expected)
{
    uint8_t frame[96];
    uint16_t n = text_frame(frame, N, command);
    CHECK_EQ(text_write(frame, n, true), 0);
    app_service();
    check_text_reply(expected);
}

/* SDO control word without looking at the reply (TX blocked tests). */
static void cw_raw(uint16_t word)
{
    const uint8_t request[8] = {0x2B, 0x40, 0x60, 0, (uint8_t)word, (uint8_t)(word >> 8)};
    rx(0x600U + N, 8, request);
}

/* ------------------------------------------------- NMT and heartbeat */

static void test_bootup_heartbeat(void)
{
    /* Boot-up 0x700+N [0] goes first, even before an SDO reply. */
    rig_start();
    R.tx_blocked = true;
    process();
    CHECK_EQ(R.sent_count, 0);
    R.tx_blocked = false;
    const uint8_t request[8] = {0x40, 0x00, 0x10, 0};
    rx(0x600U + N, 8, request);
    CHECK_EQ(R.sent_count, 0);
    process();
    CHECK_EQ(R.sent_count, 2);
    CHECK_EQ(R.sent[0].id, 0x700U + N);
    CHECK_EQ(R.sent[0].length, 1);
    CHECK_EQ(R.sent[0].data[0], 0);
    CHECK_EQ(R.sent[1].id, 0x580U + N);
    CHECK_EQ(get32(R.sent[1].data + 4), 0x00020192UL);

    /* Heartbeat every 0x1017 ms with the NMT state. */
    clear_log();
    advance(999);
    CHECK_EQ(count_sent(0x700U + N), 0);
    advance(1);
    CHECK_EQ(count_sent(0x700U + N), 1);
    CHECK_EQ(last_sent(0x700U + N)->length, 1);
    CHECK_EQ(last_sent(0x700U + N)->data[0], 127);
    nmt(1, N);
    advance(1000);
    CHECK_EQ(last_sent(0x700U + N)->data[0], 5);
    nmt(2, 0);
    advance(1000);
    CHECK_EQ(last_sent(0x700U + N)->data[0], 4);
    nmt(128, N);
    advance(1000);
    CHECK_EQ(last_sent(0x700U + N)->data[0], 127);

    /* 0x1017: 0 = off, otherwise 100..5000. */
    CHECK_EQ(RD(0x1017, 0, 2), 1000);
    CHECK_EQ(sdo_write(0x1017, 0, 99, 2), AB_VALUE);
    CHECK_EQ(sdo_write(0x1017, 0, 5001, 2), AB_VALUE);
    CHECK_EQ(sdo_write(0x1017, 0, 0, 2), 0);
    clear_log();
    advance(6000);
    CHECK_EQ(count_sent(0x700U + N), 0);
    CHECK_EQ(sdo_write(0x1017, 0, 100, 2), 0);
    clear_log();
    advance(1000);
    CHECK_EQ(count_sent(0x700U + N), 10);
    CHECK_EQ(sdo_write(0x1017, 0, 5000, 2), 0);
    CHECK_EQ(RD(0x1017, 0, 2), 5000);
}

static void test_nmt(void)
{
    rig_init();
    /* Other node, wrong length, unknown command, extended or remote: ignored. */
    const uint8_t other[2] = {1, N + 1U}, shorter[1] = {1}, unknown[2] = {3, N};
    rx(0, 2, other);
    rx(0, 1, shorter);
    rx(0, 2, unknown);
    CHECK_EQ(R.can.nmt, 127);
    joint_can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.length = 2;
    f.data[0] = 1;
    f.extended = true;
    joint_can_receive(&R.can, &f);
    f.extended = false;
    f.remote = true;
    joint_can_receive(&R.can, &f);
    CHECK_EQ(R.can.nmt, 127);

    /* Start: the event TPDOs report at once. */
    nmt(1, N);
    CHECK_EQ(R.can.nmt, 5);
    CHECK_EQ(count_sent(0x180U + N), 1);
    CHECK_EQ(count_sent(0x280U + N), 1);
    CHECK_EQ(count_sent(0x380U + N), 1);

    /* Stopped: NMT only. No SDO, PDO, SYNC or EMCY. */
    nmt(2, N);
    CHECK_EQ(R.can.nmt, 4);
    clear_log();
    const uint8_t request[8] = {0x40, 0x00, 0x10, 0};
    uint8_t reply[8];
    CHECK(!sdo_exchange(request, reply));
    rx(0x80, 0, NULL);
    advance(200);
    CHECK_EQ(count_sent(0x180U + N), 0);
    CHECK_EQ(count_sent(0x580U + N), 0);
    R.fb.faults = 1UL << 1;
    advance(1);
    CHECK_EQ(count_sent(0x80U + N), 0);
    nmt(128, 0);
    CHECK_EQ(R.can.nmt, 127);
    CHECK_EQ(count_sent(0x80U + N), 1); /* queued EMCY leaves Stopped with the node */
    R.fb.faults = 0;
    feed();

    /* Pre-operational: SDO yes, PDO no. */
    clear_log();
    advance(200);
    CHECK_EQ(count_sent(0x180U + N), 0);
    CHECK(sdo_exchange(request, reply));

    /* Reset communication: defaults return and the boot-up is sent again. */
    CHECK_EQ(sdo_write(0x1017, 0, 200, 2), 0);
    CHECK_EQ(sdo_write(0x1800, 1, 0x80000180UL + N, 4), 0);
    CHECK_EQ(sdo_write(0x1401, 1, 0x80000300UL + N, 4), 0);
    nmt(1, N);
    clear_log();
    nmt(130, N);
    CHECK_EQ(R.can.nmt, 127);
    CHECK_EQ(R.sent_count, 1);
    CHECK_EQ(R.sent[0].id, 0x700U + N);
    CHECK_EQ(R.sent[0].data[0], 0);
    CHECK_EQ(RD(0x1017, 0, 2), 1000);
    CHECK_EQ(RD(0x1800, 1, 4), 0x180U + N);
    CHECK_EQ(RD(0x1401, 1, 4), 0x300U + N);

    /* Reset node: the application resets; while it refuses, nothing changes. */
    R.refuse = 1UL << JC_NODE_RESET;
    nmt(129, N);
    CHECK_EQ(count_action(JC_NODE_RESET), 1);
    CHECK(!R.can.resetting);
    CHECK(sdo_exchange(request, reply));
    R.refuse = 0;
    nmt(129, 0);
    CHECK(R.can.resetting);
    clear_log();
    CHECK(!sdo_exchange(request, reply));
    advance(3000);
    CHECK_EQ(R.sent_count, 0);

    /* A simulation re-initialises the stack from the action: boot-up again. */
    rig_init();
    nmt(1, N);
    R.reinit_on_reset = true;
    clear_log();
    nmt(129, N);
    CHECK(!R.can.resetting);
    CHECK_EQ(R.can.nmt, 127);
    CHECK_EQ(R.sent_count, 1);
    CHECK_EQ(R.sent[0].id, 0x700U + N);
    CHECK_EQ(R.sent[0].data[0], 0);
    CHECK(sdo_exchange(request, reply));
}

static void test_nmt_stops_drive(void)
{
    /* NMT 2 / 128 in Switched On or Operation Enabled: PWM off, Switch On Disabled. */
    rig_init();
    nmt(1, N);
    enable(JOINT_CAN_MODE_PP);
    nmt(2, N);
    CHECK_EQ(st(), SOD);
    CHECK_EQ(count_action(JC_DISABLE), 1);

    rig_init();
    enable(JOINT_CAN_MODE_PV);
    nmt(128, N);
    CHECK_EQ(st(), SOD);
    CHECK_EQ(count_action(JC_DISABLE), 1);

    /* During calibration (Switched On, enabling). */
    rig_init();
    confirm();
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(cw(0x0F), 0);
    CHECK_EQ(st(), SO);
    nmt(128, N);
    CHECK_EQ(st(), SOD);
    CHECK_EQ(count_action(JC_DISABLE), 1);

    /* Reset communication and reset node stop it as well. */
    rig_init();
    enable(JOINT_CAN_MODE_PP);
    nmt(130, N);
    CHECK_EQ(st(), SOD);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    rig_init();
    enable(JOINT_CAN_MODE_PP);
    nmt(129, N);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    CHECK_EQ(count_action(JC_NODE_RESET), 1);
    CHECK(R.action[0] == JC_DISABLE);

    /* Ready to Switch On keeps its state (PWM is off anyway). */
    rig_init();
    confirm();
    CHECK_EQ(cw(0x06), 0);
    nmt(128, N);
    CHECK_EQ(st(), RTSO);
}

static void test_arm_link(void)
{
    /* Swing-arm motion started over 0x2020 (local motion, CiA 402 stays in
     * Switch On Disabled): every SDO feeds the motor watchdog, and NMT stop,
     * pre-operational and both resets stop the arm. */
    static const uint8_t commands[] = {2U, 128U, 130U, 129U};
    for (unsigned i = 0; i < sizeof(commands); ++i) {
        rig_init();
        nmt(1, N);
        R.fb.arm_active = R.fb.local_busy = true;
        R.fb.enabled = R.fb.pwm = true;
        feed();
        clear_log();
        (void)RD(0x6041, 0, 2);
        CHECK_EQ(count_action(JC_KEEPALIVE), 1);
        CHECK_EQ(st(), SOD);
        nmt(commands[i], N);
        CHECK_EQ(count_action(JC_ARM_STOP), 1);
        CHECK_EQ(count_action(JC_DISABLE), 0);
    }
    /* A local start still queued (ARMCAL aligning, arm not running yet):
     * NMT stop stops it as well. */
    rig_init();
    nmt(1, N);
    R.fb.local_busy = true;
    feed();
    clear_log();
    nmt(2, N);
    CHECK_EQ(count_action(JC_ARM_STOP), 1);
    CHECK_EQ(count_action(JC_DISABLE), 0);
    /* Not running the arm: SDO traffic is not a keepalive, NMT stop does
     * not touch the arm. */
    rig_init();
    nmt(1, N);
    clear_log();
    (void)RD(0x6041, 0, 2);
    CHECK_EQ(count_action(JC_KEEPALIVE), 0);
    nmt(2, N);
    CHECK_EQ(count_action(JC_ARM_STOP), 0);
}

/* --------------------------------------------------------------- SDO */

static void test_sdo(void)
{
    rig_init();
    uint8_t reply[8];
    /* Expedited upload command bytes: 0x4F u8, 0x4B u16, 0x43 u32. */
    const uint8_t r8[8] = {0x40, 0x01, 0x10, 0}, r16[8] = {0x40, 0x17, 0x10, 0}, r32[8] = {0x40, 0x00, 0x10, 0};
    CHECK(sdo_exchange(r8, reply));
    CHECK_EQ(reply[0], 0x4F);
    CHECK(sdo_exchange(r16, reply));
    CHECK_EQ(reply[0], 0x4B);
    CHECK_EQ(get32(reply + 4), 1000);
    CHECK(sdo_exchange(r32, reply));
    CHECK_EQ(reply[0], 0x43);
    CHECK_EQ(get32(reply + 4), 0x00020192UL);

    /* Abort codes. */
    CHECK_EQ(rd_error(0x1234, 0), AB_OBJECT);
    CHECK_EQ(rd_error(0x1000, 1), AB_SUB);
    CHECK_EQ(rd_error(0x1018, 5), AB_SUB);
    CHECK_EQ(sdo_write(0x1000, 0, 1, 4), AB_READONLY);
    CHECK_EQ(sdo_write(0x6040, 0, 6, 4), AB_LENGTH);
    CHECK_EQ(sdo_write(0x6040, 0, 6, 1), AB_LENGTH);
    CHECK_EQ(sdo_write(0x6040, 1, 6, 2), AB_SUB);
    CHECK_EQ(sdo_write(0x4321, 0, 6, 2), AB_OBJECT);
    CHECK_EQ(RD(0x2008, 0, 4), AB_OBJECT);

    /* Size not indicated (0x22): the object's own size. */
    const uint8_t unsized[8] = {0x22, 0x17, 0x10, 0, 0xF4, 0x01, 0, 0};
    CHECK(sdo_exchange(unsized, reply));
    CHECK_EQ(reply[0], 0x60);
    CHECK_EQ(RD(0x1017, 0, 2), 500);

    /* Segmented download is for 0x2020 only; block transfer and unknown
     * command specifiers are refused. */
    const uint8_t segmented[8] = {0x21, 0x17, 0x10, 0, 2, 0, 0, 0};
    CHECK(sdo_exchange(segmented, reply));
    CHECK_EQ(reply[0], 0x80);
    CHECK_EQ(get32(reply + 4), AB_COMMAND);
    const uint8_t segmented_missing[8] = {0x21, 0x34, 0x12, 0, 2, 0, 0, 0};
    CHECK(sdo_exchange(segmented_missing, reply));
    CHECK_EQ(get32(reply + 4), AB_OBJECT);
    const uint8_t block_up[8] = {0xA0, 0x00, 0x10, 0}, block_down[8] = {0xC2, 0x00, 0x10, 0},
                  ccs7[8] = {0xE0, 0x00, 0x10, 0};
    CHECK(sdo_exchange(block_up, reply));
    CHECK_EQ(get32(reply + 4), AB_COMMAND);
    CHECK(sdo_exchange(block_down, reply));
    CHECK_EQ(get32(reply + 4), AB_COMMAND);
    CHECK(sdo_exchange(ccs7, reply));
    CHECK_EQ(get32(reply + 4), AB_COMMAND);
    /* A segment without a transfer. */
    const uint8_t segment[8] = {0x60};
    CHECK(sdo_exchange(segment, reply));
    CHECK_EQ(reply[0], 0x80);
    CHECK_EQ(get32(reply + 4), AB_COMMAND);
    CHECK_EQ(RD(0x2008, 0, 4), AB_COMMAND);

    /* Client abort: no answer. Short request frame: ignored. */
    const uint8_t client_abort[8] = {0x80, 0x20, 0x20, 0, 0, 0, 4, 5};
    CHECK(!sdo_exchange(client_abort, reply));
    clear_log();
    rx(0x600U + N, 7, r32);
    process();
    CHECK_EQ(R.sent_count, 0);
    /* Another node's SDO: not ours. */
    rx(0x600U + N + 1U, 8, r32);
    process();
    CHECK_EQ(R.sent_count, 0);

    /* TX FIFO full: the reply waits and goes out with the next pass. */
    R.tx_blocked = true;
    rx(0x600U + N, 8, r32);
    process();
    CHECK_EQ(R.sent_count, 0);
    R.tx_blocked = false;
    process();
    CHECK_EQ(count_sent(0x580U + N), 1);
}

/* ------------------------------------------------- 0x2020 text channel */

static void test_text_channel(void)
{
    rig_init();
    static uint8_t out[JOINT_CAN_TEXT_REPLY_MAX];
    uint8_t frame[96], reply[8];
    uint16_t n, size;
    CHECK_EQ(RD(0x2021, 0, 1), 1);

    /* Query: request, reply not ready yet, then the reply frame. */
    n = text_frame(frame, N, "PING");
    CHECK_EQ(text_write(frame, n, true), 0);
    CHECK_EQ(R.text_calls, 1);
    CHECK_EQ(text_read(out, &size), AB_STATE);
    app_service();
    check_text_reply("OK PING\r\n");
    check_text_reply("OK PING\r\n"); /* the whole upload may be repeated */

    /* Motion goes through CiA 402 only. */
    text_command("SPEED 100", "ERR USE CIA402\r\n");
    text_command("POSITION 1000", "ERR USE CIA402\r\n");
    text_command("MOVE 10", "ERR USE CIA402\r\n");
    text_command("HOLD", "ERR USE CIA402\r\n");
    text_command("START", "ERR USE CIA402\r\n");
    text_command("START 200", "ERR USE CIA402\r\n");
    text_command("CANID 3", "ERR NOT SUPPORTED OVER CAN\r\n");
    text_command("CANRESET", "ERR NOT SUPPORTED OVER CAN\r\n");
    text_command("TELEM", "OK\r\n");
    text_command("PVEL 100", "OK\r\n");
    text_command("STOP", "OK\r\n");

    /* Download without an indicated size. */
    n = text_frame(frame, N, "PING");
    CHECK_EQ(text_write(frame, n, false), 0);
    app_service();
    check_text_reply("OK PING\r\n");

    /* Sizes: a request frame is 11..73 bytes, never expedited, sub 0 only. */
    uint8_t request[8] = {0x21, 0x20, 0x20, 0, 10, 0, 0, 0};
    CHECK(sdo_exchange(request, reply));
    CHECK_EQ(get32(reply + 4), AB_LENGTH);
    request[4] = 74;
    CHECK(sdo_exchange(request, reply));
    CHECK_EQ(get32(reply + 4), AB_LENGTH);
    const uint8_t expedited[8] = {0x23, 0x20, 0x20, 0, 1, 2, 3, 4};
    CHECK(sdo_exchange(expedited, reply));
    CHECK_EQ(get32(reply + 4), AB_LENGTH);
    const uint8_t sub_down[8] = {0x21, 0x20, 0x20, 1, 14, 0, 0, 0}, sub_up[8] = {0x40, 0x20, 0x20, 1};
    CHECK(sdo_exchange(sub_down, reply));
    CHECK_EQ(get32(reply + 4), AB_SUB);
    CHECK(sdo_exchange(sub_up, reply));
    CHECK_EQ(get32(reply + 4), AB_SUB);
    /* Indicated size not met, frame too short, frame too long. */
    n = text_frame(frame, N, "PING");
    request[4] = (uint8_t)(n + 1U);
    CHECK(sdo_exchange(request, reply));
    CHECK_EQ(reply[0], 0x60);
    uint8_t seg[8] = {0x01};
    memcpy(seg + 1, frame, 7);
    CHECK(sdo_exchange(seg, reply));
    CHECK_EQ(get32(reply + 4), AB_LENGTH);
    CHECK_EQ(text_write(frame, 10, false), AB_LENGTH);
    uint8_t big[80];
    memset(big, 'A', sizeof(big));
    CHECK_EQ(text_write(big, sizeof(big), false), AB_LENGTH);
    CHECK_EQ(R.can.last_abort, AB_LENGTH);

    /* Another node's frame or a refused request: 0x08000022. */
    n = text_frame(frame, N + 1U, "PING");
    CHECK_EQ(text_write(frame, n, true), AB_STATE);
    R.text_refuse = true;
    n = text_frame(frame, N, "PING");
    CHECK_EQ(text_write(frame, n, true), AB_STATE);
    R.text_refuse = false;

    /* One request at a time. */
    CHECK_EQ(text_write(frame, n, true), 0);
    CHECK_EQ(text_write(frame, n, true), AB_STATE);
    CHECK_EQ(text_read(out, &size), AB_STATE);
    app_service();
    check_text_reply("OK PING\r\n");

    /* Toggle error. */
    request[4] = (uint8_t)n;
    CHECK(sdo_exchange(request, reply));
    seg[0] = 0x10;
    CHECK(sdo_exchange(seg, reply));
    CHECK_EQ(get32(reply + 4), AB_TOGGLE);

    /* A lost answer: the repeated segment gets the same answer, nothing runs twice. */
    unsigned calls = R.text_calls;
    CHECK(sdo_exchange(request, reply));
    uint8_t seg1[8] = {0x00}, seg2[8] = {0};
    memcpy(seg1 + 1, frame, 7);
    seg2[0] = (uint8_t)(0x10U | ((7U - (n - 7U)) << 1) | 1U);
    memcpy(seg2 + 1, frame + 7, n - 7U);
    CHECK(sdo_exchange(seg1, reply));
    CHECK_EQ(reply[0], 0x20);
    CHECK(sdo_exchange(seg1, reply));
    CHECK_EQ(reply[0], 0x20);
    CHECK(sdo_exchange(seg2, reply));
    CHECK_EQ(reply[0], 0x30);
    CHECK_EQ(R.text_calls, calls + 1U);
    CHECK(sdo_exchange(seg2, reply));
    CHECK_EQ(reply[0], 0x30);
    CHECK_EQ(R.text_calls, calls + 1U);
    app_service();
    const uint8_t up[8] = {0x40, 0x20, 0x20, 0}, up0[8] = {0x60}, up1[8] = {0x70};
    uint8_t first[8], again[8];
    CHECK(sdo_exchange(up, reply));
    CHECK_EQ(reply[0], 0x41);
    CHECK_EQ(get32(reply + 4), 19);
    CHECK(sdo_exchange(up0, first));
    CHECK(sdo_exchange(up0, again));
    CHECK(memcmp(first, again, 8) == 0);
    CHECK_EQ(first[0], 0x00);
    CHECK_EQ(first[1], 0xA5);
    CHECK(sdo_exchange(up1, reply));
    CHECK_EQ(reply[0], 0x10);
    CHECK_EQ(reply[2], 'O'); /* bytes 7..13: length high byte, then the text */
    /* More than 1 s later a repeat is a new, out-of-sequence request. */
    advance(1000);
    CHECK(sdo_exchange(up1, reply));
    CHECK_EQ(reply[0], 0x80);
    CHECK_EQ(get32(reply + 4), AB_COMMAND);

    /* An idle transfer expires after 1 s. */
    CHECK(sdo_exchange(request, reply));
    CHECK_EQ(reply[0], 0x60);
    advance(1000);
    CHECK(sdo_exchange(seg1, reply));
    CHECK_EQ(get32(reply + 4), AB_COMMAND);

    /* A long reply (several segments) arrives intact. */
    static uint8_t long_reply[600];
    for (unsigned i = 0; i < sizeof(long_reply); ++i) { long_reply[i] = (uint8_t)(i * 7U); }
    n = text_frame(frame, N, "PING");
    CHECK_EQ(text_write(frame, n, true), 0);
    char line[RS485_COMMAND_MAX + 1U];
    CHECK(joint_rs485_command(&R.text, line));
    joint_rs485_finish(&R.text);
    CHECK(joint_can_text_reply(&R.can, long_reply, sizeof(long_reply)));
    CHECK(!joint_can_text_reply(&R.can, long_reply, sizeof(long_reply))); /* nothing pending */
    CHECK_EQ(text_read(out, &size), 0);
    CHECK_EQ(size, sizeof(long_reply));
    CHECK(memcmp(out, long_reply, sizeof(long_reply)) == 0);

    /* Without a text channel the object does not exist. */
    joint_can_io_t io = R.can.io;
    io.text = NULL;
    joint_can_init(&R.can, &io, N, R.now);
    process();
    CHECK_EQ(RD(0x2021, 0, 1), 0);
    CHECK_EQ(rd_error(0x2020, 0), AB_OBJECT);
}

/* ---------------------------------------------------- object dictionary */

static void test_objects_read(void)
{
    rig_init();
    R.fb.position_counts = 163840LL * 2 + 40960; /* 2.25 output turns */
    R.fb.position_target_counts = 163840;
    R.fb.speed_mrpm = 10000;
    R.fb.target_speed_mrpm = -5000;
    R.fb.iq_ma = -1234;
    R.fb.iq_reference_ma = 2000;
    R.fb.limit_min_counts = -163840;
    R.fb.limit_max_counts = 163840;
    R.fb.power_flags = 0x20;
    R.fb.motor = 2;
    R.fb.confirmed = true;
    R.fb.performance = true;
    R.fb.current_limit_ma = 1500;
    R.fb.speed_valid = true;
    R.fb.fault_snapshot.faults = 0x10;
    R.fb.fault_snapshot.mode = 3;
    R.fb.fault_snapshot.speed_mrpm = -7;
    R.fb.fault_snapshot.bus_mv = 23000;
    R.fb.fault_snapshot.calibration_reason = 6;
    feed();

    /* Communication objects. */
    CHECK_EQ(RD(0x1000, 0, 4), 0x00020192UL);
    CHECK_EQ(RD(0x1001, 0, 1), 0);
    CHECK_EQ(RD(0x1005, 0, 4), 0x80);
    CHECK_EQ(RD(0x1017, 0, 2), 1000);
    CHECK_EQ(RD(0x1018, 0, 1), 4);
    CHECK_EQ(RD(0x1018, 1, 4), 0);
    CHECK_EQ(RD(0x1018, 2, 4), 0x47320001UL);
    CHECK_EQ(RD(0x1018, 3, 4), 0x00030000UL);
    CHECK_EQ(RD(0x1018, 4, 4), 0x12345678UL);
    for (unsigned i = 0; i < 2U; ++i) {
        uint16_t index = (uint16_t)(0x1400U + i);
        CHECK_EQ(RD(index, 0, 1), 2);
        CHECK_EQ(RD(index, 1, 4), 0x200U + 0x100U * i + N);
        CHECK_EQ(RD(index, 2, 1), 255);
        CHECK_EQ(rd_error(index, 3), AB_SUB);
    }
    CHECK_EQ(RD(0x1600, 0, 1), 3);
    CHECK_EQ(RD(0x1600, 1, 4), 0x60400010UL);
    CHECK_EQ(RD(0x1600, 2, 4), 0x60600008UL);
    CHECK_EQ(RD(0x1600, 3, 4), 0x607A0020UL);
    CHECK_EQ(rd_error(0x1600, 4), AB_SUB);
    CHECK_EQ(RD(0x1601, 0, 1), 2);
    CHECK_EQ(RD(0x1601, 1, 4), 0x60400010UL);
    CHECK_EQ(RD(0x1601, 2, 4), 0x60FF0020UL);
    CHECK_EQ(rd_error(0x1601, 3), AB_SUB);
    const uint16_t events[3] = {10, 10, 100};
    for (unsigned i = 0; i < 3U; ++i) {
        uint16_t index = (uint16_t)(0x1800U + i);
        CHECK_EQ(RD(index, 0, 1), 5);
        CHECK_EQ(RD(index, 1, 4), 0x180U + 0x100U * i + N);
        CHECK_EQ(RD(index, 2, 1), 255);
        CHECK_EQ(RD(index, 3, 2), 0);
        CHECK_EQ(rd_error(index, 4), AB_SUB);
        CHECK_EQ(RD(index, 5, 2), events[i]);
        CHECK_EQ(rd_error(index, 6), AB_SUB);
    }
    const uint32_t maps[3][3] = {{0x60410010UL, 0x60610008UL, 0x60640020UL},
                                 {0x606C0020UL, 0x20060010UL, 0x20070010UL},
                                 {0x603F0010UL, 0x20090020UL, 0x200E0010UL}};
    for (unsigned i = 0; i < 3U; ++i) {
        uint16_t index = (uint16_t)(0x1A00U + i);
        CHECK_EQ(RD(index, 0, 1), 3);
        for (uint8_t s = 1; s <= 3U; ++s) { CHECK_EQ(RD(index, s, 4), maps[i][s - 1U]); }
        CHECK_EQ(rd_error(index, 4), AB_SUB);
    }

    /* Vendor objects. */
    CHECK_EQ(RD(0x2000, 0, 1), N);
    CHECK_EQ(RD(0x2001, 0, 1), 2);
    CHECK_EQ(RD(0x2002, 0, 1), 1);
    CHECK_EQ(RD(0x2003, 0, 2), 300);
    CHECK_EQ(RD(0x2006, 0, 2), (uint16_t)-1234);
    CHECK_EQ(RD(0x2007, 0, 2), 24000);
    CHECK_EQ(RD(0x2009, 0, 4), 0);
    CHECK_EQ(RD(0x200A, 0, 2), GEAR);
    CHECK_EQ(RD(0x200B, 0, 2), 1U | 2U | 64U);
    CHECK_EQ(RD(0x200C, 0, 4), 0x20);
    CHECK_EQ(RD(0x200D, 0, 2), 3000);
    CHECK_EQ(RD(0x200E, 0, 2), 354);
    CHECK_EQ(RD(0x200F, 0, 2), (uint16_t)-50);
    CHECK_EQ(RD(0x2010, 0, 1), 11);
    CHECK_EQ(RD(0x2010, 1, 4), 0x10);
    CHECK_EQ(RD(0x2010, 2, 4), 3);
    CHECK_EQ(RD(0x2010, 3, 4), (uint32_t)-7);
    CHECK_EQ(RD(0x2010, 10, 4), 23000);
    CHECK_EQ(RD(0x2010, 11, 4), 6);
    CHECK_EQ(rd_error(0x2010, 12), AB_SUB);
    CHECK_EQ(RD(0x2011, 0, 1), 4);
    CHECK_EQ(RD(0x2011, 1, 4), (uint32_t)-5000);
    CHECK_EQ(RD(0x2011, 2, 4), 2000);
    CHECK_EQ(RD(0x2011, 3, 4), 1500);
    CHECK_EQ(RD(0x2011, 4, 4), 1);
    CHECK_EQ(rd_error(0x2011, 5), AB_SUB);
    R.fb.can_tec = 96; R.fb.can_rec = 7; R.fb.can_bo = 3; R.fb.can_lost = 12;
    feed();
    CHECK_EQ(RD(0x2012, 0, 1), 4);
    CHECK_EQ(RD(0x2012, 1, 4), 96);
    CHECK_EQ(RD(0x2012, 2, 4), 7);
    CHECK_EQ(RD(0x2012, 3, 4), 3);
    CHECK_EQ(RD(0x2012, 4, 4), 12);
    CHECK_EQ(rd_error(0x2012, 5), AB_SUB);
    /* Removed objects. */
    CHECK_EQ(rd_error(0x2005, 0), AB_OBJECT);
    CHECK_EQ(rd_error(0x2022, 0), AB_OBJECT);
    CHECK_EQ(rd_error(0x2023, 0), AB_OBJECT);
    CHECK_EQ(rd_error(0x2024, 0), AB_OBJECT);
    CHECK_EQ(rd_error(0x2025, 0), AB_OBJECT);

    /* CiA 402 objects, output-shaft units. */
    CHECK_EQ(RD(0x603F, 0, 2), 0);
    CHECK_EQ(RD(0x6040, 0, 2), 0);
    CHECK_EQ(RD(0x6041, 0, 2), sw());
    CHECK_EQ(RD(0x605A, 0, 2), 0);
    CHECK_EQ(RD(0x6060, 0, 1), 1);
    CHECK_EQ(RD(0x6061, 0, 1), 1);
    CHECK_EQ(RD(0x6062, 0, 4), 810000);      /* stopped: actual */
    CHECK_EQ(RD(0x6064, 0, 4), 810000);
    CHECK_EQ(RD(0x606B, 0, 4), 0);           /* stopped: 0 */
    CHECK_EQ(RD(0x606C, 0, 4), 6000);        /* 10 rpm motor = 1 rpm output = 6 deg/s */
    CHECK_EQ(RD(0x6079, 0, 4), 24000);
    CHECK_EQ(RD(0x607A, 0, 4), 0);
    CHECK_EQ(RD(0x607D, 0, 1), 2);
    CHECK_EQ(RD(0x607D, 1, 4), (uint32_t)-360000);
    CHECK_EQ(RD(0x607D, 2, 4), 360000);
    CHECK_EQ(rd_error(0x607D, 3), AB_SUB);
    CHECK_EQ(RD(0x607F, 0, 4), 1800000);     /* RMAX 3000 rpm / 10 */
    CHECK_EQ(RD(0x6081, 0, 4), 600000);      /* PVEL 1000 rpm / 10 */
    CHECK_EQ(RD(0x608F, 0, 1), 2);
    CHECK_EQ(RD(0x608F, 1, 4), 16384);
    CHECK_EQ(RD(0x608F, 2, 4), 1);
    CHECK_EQ(RD(0x6091, 0, 1), 2);
    CHECK_EQ(RD(0x6091, 1, 4), GEAR);
    CHECK_EQ(RD(0x6091, 2, 4), 1);
    CHECK_EQ(RD(0x6092, 0, 1), 2);
    CHECK_EQ(RD(0x6092, 1, 4), 360000);
    CHECK_EQ(RD(0x6092, 2, 4), 1);
    CHECK_EQ(rd_error(0x6092, 3), AB_SUB);
    CHECK_EQ(RD(0x6098, 0, 1), 37);
    CHECK_EQ(RD(0x60FF, 0, 4), 0);
    CHECK_EQ(RD(0x6502, 0, 4), 0x25);

    /* Running: demand and velocity demand follow the loop. */
    R.fb.running = true;
    feed();
    CHECK_EQ(RD(0x6062, 0, 4), 360000);
    CHECK_EQ(RD(0x606B, 0, 4), (uint32_t)-3000);
    /* Negative positions and invalid sensors. */
    R.fb.running = false;
    R.fb.position_counts = -204800; /* -1.25 turns */
    R.fb.mos_valid = false;
    R.fb.motor_valid = false;
    feed();
    CHECK_EQ(RD(0x6064, 0, 4), (uint32_t)-450000);
    CHECK_EQ(RD(0x200E, 0, 2), 0x8000);
    CHECK_EQ(RD(0x200F, 0, 2), 0x8000);
    /* 0x200B bits. */
    R.fb.running = R.fb.enabled = R.fb.pwm = R.fb.local_busy = true;
    R.fb.ready = R.fb.confirmed = R.fb.calibrated = false;
    feed();
    CHECK_EQ(RD(0x200B, 0, 2), 4U | 8U | 16U | 32U);
}

static void test_objects_write(void)
{
    rig_init();
    /* Read-only objects. */
    CHECK_EQ(sdo_write(0x1001, 0, 0, 1), AB_READONLY);
    CHECK_EQ(sdo_write(0x1018, 3, 0, 4), AB_READONLY);
    CHECK_EQ(sdo_write(0x6041, 0, 0, 2), AB_READONLY);
    CHECK_EQ(sdo_write(0x6061, 0, 1, 1), AB_READONLY);
    CHECK_EQ(sdo_write(0x6064, 0, 0, 4), AB_READONLY);
    CHECK_EQ(sdo_write(0x2009, 0, 0, 4), AB_READONLY);
    CHECK_EQ(sdo_write(0x1400, 2, 254, 1), AB_READONLY);
    CHECK_EQ(sdo_write(0x1600, 1, 0, 4), AB_READONLY);
    CHECK_EQ(sdo_write(0x1A00, 0, 0, 1), AB_READONLY);
    CHECK_EQ(sdo_write(0x1800, 3, 10, 2), AB_READONLY);
    CHECK_EQ(sdo_write(0x1800, 0, 5, 1), AB_READONLY);

    /* 0x2001 motor model 1..4, only in Switch On Disabled. */
    CHECK_EQ(sdo_write(0x2001, 0, 0, 1), AB_VALUE);
    CHECK_EQ(sdo_write(0x2001, 0, 5, 1), AB_VALUE);
    CHECK_EQ(count_action(JC_MOTOR), 0);
    CHECK(!(sw() & 0x4000U));
    CHECK_EQ(sdo_write(0x2001, 0, 3, 1), 0);
    CHECK_EQ(last_value(JC_MOTOR), 3);
    CHECK(sw() & 0x4000U);
    CHECK_EQ(RD(0x2001, 0, 1), 3);
    R.refuse = 1UL << JC_MOTOR;
    CHECK_EQ(sdo_write(0x2001, 0, 2, 1), AB_STATE);
    R.refuse = 0;
    R.fb.local_busy = true;
    feed();
    CHECK_EQ(sdo_write(0x2001, 0, 2, 1), AB_STATE);
    R.fb.local_busy = false;
    R.fb.confirmed = true;
    R.fb.motor = 3;
    feed();
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(sdo_write(0x2001, 0, 2, 1), AB_STATE);
    CHECK_EQ(sdo_write(0x2002, 0, 1, 1), AB_STATE);
    CHECK_EQ(cw(0x00), 0);

    /* 0x2002 PERF 0/1. */
    CHECK_EQ(sdo_write(0x2002, 0, 2, 1), AB_VALUE);
    CHECK_EQ(sdo_write(0x2002, 0, 1, 1), 0);
    CHECK_EQ(last_value(JC_PERFORMANCE), 1);
    CHECK_EQ(RD(0x2002, 0, 1), 1);

    /* 0x2003 control timeout 50..1000. */
    CHECK_EQ(sdo_write(0x2003, 0, 49, 2), AB_VALUE);
    CHECK_EQ(sdo_write(0x2003, 0, 1001, 2), AB_VALUE);
    CHECK_EQ(sdo_write(0x2003, 0, 50, 2), 0);
    CHECK_EQ(sdo_write(0x2003, 0, 1000, 2), 0);
    CHECK_EQ(RD(0x2003, 0, 2), 1000);

    /* 0x6060 modes 1, 3, 6. */
    CHECK_EQ(sdo_write(0x6060, 0, 0, 1), AB_VALUE);
    CHECK_EQ(sdo_write(0x6060, 0, 2, 1), AB_VALUE);
    CHECK_EQ(sdo_write(0x6060, 0, 0xFF, 1), AB_VALUE);
    CHECK_EQ(sdo_write(0x6060, 0, 6, 1), 0);
    CHECK_EQ(RD(0x6061, 0, 1), 6);
    CHECK_EQ(sdo_write(0x6060, 0, 3, 1), 0);
    CHECK_EQ(RD(0x6060, 0, 1), 3);

    /* 0x607A / 0x60FF store the value (no motion outside Operation Enabled). */
    CHECK_EQ(sdo_write(0x607A, 0, (uint32_t)-5, 4), 0);
    CHECK_EQ(RD(0x607A, 0, 4), (uint32_t)-5);
    CHECK_EQ(sdo_write(0x60FF, 0, 60000, 4), 0);
    CHECK_EQ(RD(0x60FF, 0, 4), 60000);
    CHECK_EQ(count_action(JC_POSITION) + count_action(JC_VELOCITY), 0);

    /* 0x6081 profile velocity: 1..RMAX at the motor, rounded up. */
    CHECK_EQ(sdo_write(0x6081, 0, 0, 4), AB_VALUE);
    CHECK_EQ(sdo_write(0x6081, 0, 1800001, 4), AB_VALUE);
    CHECK_EQ(sdo_write(0x6081, 0, 600000, 4), 0); /* unchanged: no request */
    CHECK_EQ(count_action(JC_PROFILE_SPEED), 0);
    CHECK_EQ(sdo_write(0x6081, 0, 300000, 4), 0);
    CHECK_EQ(last_value(JC_PROFILE_SPEED), 500);
    CHECK_EQ(sdo_write(0x6081, 0, 1, 4), 0);
    CHECK_EQ(last_value(JC_PROFILE_SPEED), 1);
    CHECK_EQ(sdo_write(0x6081, 0, 1800000, 4), 0);
    CHECK_EQ(last_value(JC_PROFILE_SPEED), 3000);
    R.refuse = 1UL << JC_PROFILE_SPEED;
    CHECK_EQ(sdo_write(0x6081, 0, 6000, 4), AB_STATE);
    R.refuse = 0;

    /* 0x6098 homing method 35 / 37. */
    CHECK_EQ(sdo_write(0x6098, 0, 36, 1), AB_VALUE);
    CHECK_EQ(sdo_write(0x6098, 0, 0, 1), AB_VALUE);
    CHECK_EQ(sdo_write(0x6098, 0, 35, 1), 0);
    CHECK_EQ(RD(0x6098, 0, 1), 35);
    CHECK_EQ(sdo_write(0x6098, 0, 37, 1), 0);

    /* 0x607D soft limits: only with PLIM on and the drive stopped. */
    R.fb.limit_min_counts = -163840;
    R.fb.limit_max_counts = 163840;
    feed();
    CHECK_EQ(sdo_write(0x607D, 1, (uint32_t)-720000, 4), AB_STATE);
    R.fb.limits_enabled = true;
    feed();
    CHECK_EQ(sdo_write(0x607D, 1, (uint32_t)-720000, 4), 0);
    CHECK_EQ(last_value(JC_LIMITS), -327680);
    CHECK_EQ(last_value2(JC_LIMITS), 163840);
    CHECK_EQ(RD(0x607D, 1, 4), (uint32_t)-720000);
    R.fb.limit_min_counts = -327680;
    feed();
    CHECK_EQ(sdo_write(0x607D, 2, 720000, 4), 0);
    CHECK_EQ(last_value(JC_LIMITS), -327680);
    CHECK_EQ(last_value2(JC_LIMITS), 327680);
    R.fb.limit_max_counts = 327680;
    feed();
    CHECK_EQ(sdo_write(0x607D, 1, 720000, 4), AB_VALUE);  /* min must stay below max */
    CHECK_EQ(sdo_write(0x607D, 2, (uint32_t)-720000, 4), AB_VALUE);
    R.refuse = 1UL << JC_LIMITS;
    CHECK_EQ(sdo_write(0x607D, 1, 0, 4), AB_VALUE);
    R.refuse = 0;
    R.fb.local_busy = true;
    feed();
    CHECK_EQ(sdo_write(0x607D, 1, 0, 4), AB_STATE);
    R.fb.local_busy = false;
    feed();
    /* Beyond the motor target range (gear 100: 1e9 counts = 219726 deg). */
    R.fb.gear = 100;
    feed();
    CHECK_EQ(sdo_write(0x607D, 2, 300000000, 4), AB_VALUE);
    R.fb.gear = GEAR;
    feed();
    enable(JOINT_CAN_MODE_PP);
    CHECK_EQ(sdo_write(0x607D, 1, 0, 4), AB_STATE);
    /* PVEL may change while running. */
    CHECK_EQ(sdo_write(0x6081, 0, 60000, 4), 0);
    CHECK_EQ(last_value(JC_PROFILE_SPEED), 100);
    /* Model and PERF only in Switch On Disabled. */
    CHECK_EQ(sdo_write(0x2001, 0, 1, 1), AB_STATE);
    CHECK_EQ(sdo_write(0x2002, 0, 0, 1), AB_STATE);
}

/* --------------------------------------------------------------- PDO */

static void test_pdo(void)
{
    rig_init();
    confirm();
    R.fb.position_counts = 40960; /* 90 deg */
    R.fb.speed_mrpm = 10000;
    R.fb.iq_ma = -100;
    feed();

    /* Pre-operational: PDOs neither sent nor received. */
    const uint8_t r1[7] = {0x06, 0x00, 3, 0xC8, 0xAF, 0x00, 0x00};
    rx(0x200U + N, 7, r1);
    advance(200);
    CHECK_EQ(st(), SOD);
    CHECK_EQ(count_sent(0x180U + N), 0);

    /* Operational: all three at once, then by event timer. */
    nmt(1, N);
    const joint_can_frame_t *t = last_sent(0x180U + N);
    CHECK(t != NULL);
    if (t) {
        CHECK_EQ(t->length, 7);
        CHECK_EQ(get16(t->data), sw());
        CHECK_EQ(t->data[2], 1);
        CHECK_EQ(get32(t->data + 3), 90000);
    }
    t = last_sent(0x280U + N);
    CHECK(t != NULL);
    if (t) {
        CHECK_EQ(t->length, 8);
        CHECK_EQ(get32(t->data), 6000);
        CHECK_EQ(get16(t->data + 4), (uint16_t)-100);
        CHECK_EQ(get16(t->data + 6), 24000);
    }
    t = last_sent(0x380U + N);
    CHECK(t != NULL);
    if (t) {
        CHECK_EQ(t->length, 8);
        CHECK_EQ(get16(t->data), 0);
        CHECK_EQ(get32(t->data + 2), 0);
        CHECK_EQ(get16(t->data + 6), 354);
    }
    clear_log();
    advance(9);
    CHECK_EQ(count_sent(0x180U + N), 0);
    advance(1);
    CHECK_EQ(count_sent(0x180U + N), 1);
    CHECK_EQ(count_sent(0x280U + N), 1);
    advance(90);
    CHECK_EQ(count_sent(0x180U + N), 10);
    CHECK_EQ(count_sent(0x280U + N), 10);
    CHECK_EQ(count_sent(0x380U + N), 1);

    /* COB-ID bit 31 disables, clearing it enables; the ID itself is fixed. */
    CHECK_EQ(sdo_write(0x1800, 1, 0x80000180UL + N, 4), 0);
    CHECK_EQ(RD(0x1800, 1, 4), 0x80000180UL + N);
    clear_log();
    advance(50);
    CHECK_EQ(count_sent(0x180U + N), 0);
    CHECK_EQ(count_sent(0x280U + N), 5);
    CHECK_EQ(sdo_write(0x1800, 1, 0x180U + N, 4), 0);
    clear_log();
    advance(10);
    CHECK_EQ(count_sent(0x180U + N), 1);
    CHECK_EQ(sdo_write(0x1800, 1, 0x181U + N, 4), AB_VALUE);
    CHECK_EQ(sdo_write(0x1801, 1, 0x80000180UL + N, 4), AB_VALUE);
    CHECK_EQ(sdo_write(0x1802, 1, 0x780U + N, 4), AB_VALUE);

    /* Transmission type: 1 = per SYNC, 254/255 = event timer. */
    CHECK_EQ(sdo_write(0x1801, 2, 0, 1), AB_VALUE);
    CHECK_EQ(sdo_write(0x1801, 2, 2, 1), AB_VALUE);
    CHECK_EQ(sdo_write(0x1801, 2, 253, 1), AB_VALUE);
    CHECK_EQ(sdo_write(0x1801, 2, 1, 1), 0);
    CHECK_EQ(RD(0x1801, 2, 1), 1);
    CHECK_EQ(sdo_write(0x1800, 5, 0, 2), 0); /* TPDO1 event timer off */
    clear_log();
    advance(100);
    CHECK_EQ(count_sent(0x180U + N), 0);
    CHECK_EQ(count_sent(0x280U + N), 0);
    rx(0x80, 0, NULL);
    process();
    CHECK_EQ(count_sent(0x280U + N), 1);
    const uint8_t counter = 7;
    rx(0x80, 1, &counter);
    process();
    CHECK_EQ(count_sent(0x280U + N), 2);
    const uint8_t two[2] = {1, 2};
    rx(0x80, 2, two); /* not a SYNC frame */
    process();
    CHECK_EQ(count_sent(0x280U + N), 2);
    CHECK_EQ(count_sent(0x180U + N), 0); /* type 255 ignores SYNC */
    /* A disabled type-1 TPDO ignores SYNC. */
    CHECK_EQ(sdo_write(0x1801, 1, 0x80000280UL + N, 4), 0);
    rx(0x80, 0, NULL);
    process();
    CHECK_EQ(count_sent(0x280U + N), 2);
    CHECK_EQ(sdo_write(0x1801, 1, 0x280U + N, 4), 0);
    CHECK_EQ(sdo_write(0x1801, 2, 254, 1), 0);
    clear_log();
    advance(10);
    CHECK_EQ(count_sent(0x280U + N), 1);
    CHECK_EQ(sdo_write(0x1800, 5, 20, 2), 0);
    clear_log();
    advance(40);
    CHECK_EQ(count_sent(0x180U + N), 2);
    /* SYNC in pre-operational: nothing. */
    CHECK_EQ(sdo_write(0x1801, 2, 1, 1), 0);
    nmt(128, N);
    clear_log();
    rx(0x80, 0, NULL);
    process();
    CHECK_EQ(count_sent(0x280U + N), 0);

    /* TX FIFO full: the TPDO stays pending and leaves later. */
    rig_init();
    nmt(1, N);
    clear_log();
    R.tx_blocked = true;
    advance(10);
    R.tx_blocked = false;
    process();
    CHECK_EQ(count_sent(0x180U + N), 1);
    CHECK_EQ(count_sent(0x280U + N), 1);

    /* RPDO1: control word, mode, target position. */
    rig_init();
    confirm();
    nmt(1, N);
    rx(0x200U + N, 7, r1);
    CHECK_EQ(st(), RTSO);
    CHECK_EQ(R.can.mode, 3);
    CHECK_EQ(RD(0x607A, 0, 4), 45000);
    /* Wrong length: ignored. */
    const uint8_t r1_on[8] = {0x07, 0x00, 1, 0, 0, 0, 0, 0};
    rx(0x200U + N, 8, r1_on);
    rx(0x200U + N, 6, r1_on);
    CHECK_EQ(st(), RTSO);
    /* Disabled by COB-ID bit 31. */
    CHECK_EQ(sdo_write(0x1400, 1, 0x80000200UL + N, 4), 0);
    rx(0x200U + N, 7, r1_on);
    CHECK_EQ(st(), RTSO);
    CHECK_EQ(sdo_write(0x1400, 1, 0x200U + N, 4), 0);
    rx(0x200U + N, 7, r1_on);
    CHECK_EQ(st(), SO);
    CHECK_EQ(R.can.mode, 1);
    CHECK_EQ(sdo_write(0x1400, 1, 0x201U + N, 4), AB_VALUE);
    /* RPDO2: control word, target velocity. */
    const uint8_t r2[6] = {0x06, 0x00, 0x60, 0xEA, 0x00, 0x00};
    rx(0x300U + N, 6, r2);
    CHECK_EQ(st(), RTSO);
    CHECK_EQ(RD(0x60FF, 0, 4), 60000);
    const uint8_t r2_on[7] = {0x07, 0x00, 0, 0, 0, 0, 0};
    rx(0x300U + N, 7, r2_on);
    CHECK_EQ(st(), RTSO);
    CHECK_EQ(sdo_write(0x1401, 1, 0x80000300UL + N, 4), 0);
    rx(0x300U + N, 6, r2_on);
    CHECK_EQ(st(), RTSO);
    CHECK_EQ(sdo_write(0x1401, 1, 0x300U + N, 4), 0);
    rx(0x300U + N, 6, r2_on);
    CHECK_EQ(st(), SO);
    /* Another node's PDO. */
    const uint8_t r2_off[6] = {0x00, 0x00, 0, 0, 0, 0};
    rx(0x301U + N, 6, r2_off);
    CHECK_EQ(st(), SO);
}

/* ----------------------------------------------------- state machine */

static void test_states(void)
{
    rig_init();
    /* Power-on: Switch On Disabled, PWM off, model not confirmed. */
    CHECK_EQ(st(), SOD);
    CHECK_EQ(sw(), 0x0250);
    CHECK(!joint_can_owns_control(&R.can));

    /* Shutdown before 0x2001: refused. */
    CHECK_EQ(cw(0x06), AB_STATE);
    CHECK_EQ(st(), SOD);
    confirm();
    CHECK_EQ(sw(), 0x4250);
    /* H1/RS485 motion running: refused. */
    R.fb.local_busy = true;
    feed();
    CHECK_EQ(cw(0x06), AB_STATE);
    R.fb.local_busy = false;
    feed();
    /* Commands that need a higher state. */
    CHECK_EQ(cw(0x07), AB_STATE);
    CHECK_EQ(cw(0x0F), AB_STATE);
    CHECK_EQ(st(), SOD);

    /* SOD -> RTSO -> SO -> RTSO -> SOD. */
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(st(), RTSO);
    CHECK_EQ(sw() & 0x6FU, 0x21);
    CHECK(joint_can_owns_control(&R.can));
    CHECK_EQ(cw(0x07), 0);
    CHECK_EQ(st(), SO);
    CHECK_EQ(sw() & 0x6FU, 0x23);
    CHECK(joint_can_owns_control(&R.can));
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(st(), RTSO);
    CHECK_EQ(cw(0x00), 0);
    CHECK_EQ(st(), SOD);
    CHECK(!joint_can_owns_control(&R.can));
    /* Quick Stop and Disable Voltage from RTSO / SO. */
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(cw(0x02), 0);
    CHECK_EQ(st(), SOD);
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(cw(0x07), 0);
    CHECK_EQ(cw(0x0B), 0); /* bit 2 = 0: Quick Stop */
    CHECK_EQ(st(), SOD);
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(cw(0x07), 0);
    CHECK_EQ(cw(0x0D), 0); /* bit 1 = 0: Disable Voltage */
    CHECK_EQ(st(), SOD);
    CHECK_EQ(count_action(JC_DISABLE), 0); /* power was never on */
    /* Disable Operation in SO without a start: stays. */
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(cw(0x07), 0);
    CHECK_EQ(cw(0x07), 0);
    CHECK_EQ(st(), SO);

    /* Enable Operation: start (with calibration), stay in SO meanwhile. */
    clear_log();
    CHECK_EQ(cw(0x0F), 0);
    CHECK_EQ(st(), SO);
    CHECK_EQ(count_action(JC_ENABLE), 1);
    CHECK_EQ(last_value(JC_ENABLE), 1);
    CHECK_EQ(count_action(JC_KEEPALIVE), 1);
    R.fb.calibrating = true;
    R.fb.enabled = R.fb.pwm = true;
    feed();
    CHECK_EQ(st(), SO);
    CHECK_EQ(sw() & 0x806FU, 0x8023);
    /* Any SDO request during the calibration feeds the motor watchdog. */
    clear_log();
    (void)RD(0x6041, 0, 2);
    CHECK_EQ(count_action(JC_KEEPALIVE), 1);
    CHECK_EQ(cw(0x0F), 0); /* repeated Enable: no second start */
    CHECK_EQ(count_action(JC_ENABLE), 0);
    /* Calibration done, loop running: Operation Enabled. */
    R.fb.reached = true;
    motor_on();
    CHECK_EQ(st(), OE);
    CHECK_EQ(sw() & 0x806FU, 0x0027);
    CHECK(joint_can_owns_control(&R.can));

    /* Disable Operation: PWM off, Switched On. */
    clear_log();
    CHECK_EQ(cw(0x07), 0);
    CHECK_EQ(st(), SO);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    motor_off();
    CHECK_EQ(st(), SO);
    /* Enable from RTSO in one step (Switch On implied). */
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(st(), RTSO);
    clear_log();
    CHECK_EQ(cw(0x0F), 0);
    CHECK_EQ(st(), SO);
    CHECK_EQ(count_action(JC_ENABLE), 1);
    motor_on();
    CHECK_EQ(st(), OE);
    /* Shutdown from OE: PWM off, RTSO. */
    clear_log();
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(st(), RTSO);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    motor_off();
    /* Disable Voltage from OE. */
    enable(JOINT_CAN_MODE_PP);
    CHECK_EQ(cw(0x00), 0);
    CHECK_EQ(st(), SOD);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    motor_off();

    /* Quick Stop from OE: QSA while the bridge turns off, then SOD. */
    enable(JOINT_CAN_MODE_PP);
    CHECK_EQ(cw(0x02), 0);
    CHECK_EQ(st(), QSA);
    CHECK_EQ(sw() & 0x6FU, 0x07);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    CHECK(joint_can_owns_control(&R.can));
    CHECK_EQ(cw(0x0F), AB_STATE);
    CHECK_EQ(cw(0x06), AB_STATE);
    feed();
    CHECK_EQ(st(), QSA);
    motor_off();
    CHECK_EQ(st(), SOD);

    /* Disable Operation during the calibration: abort the start. */
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(cw(0x0F), 0);
    clear_log();
    CHECK_EQ(cw(0x07), 0);
    CHECK_EQ(st(), SO);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    CHECK(!R.can.enabling);

    /* Start refused (not ready, or by the application). */
    R.fb.ready = false;
    feed();
    CHECK_EQ(cw(0x0F), AB_STATE);
    CHECK_EQ(st(), SO);
    R.fb.ready = true;
    feed();
    R.refuse = 1UL << JC_ENABLE;
    CHECK_EQ(cw(0x0F), AB_STATE);
    CHECK_EQ(st(), SO);
    R.refuse = 0;
    CHECK_EQ(cw(0x07), 0);

    /* Start never completes: back to SO after 10 s. */
    clear_log();
    CHECK_EQ(cw(0x0F), 0);
    CHECK_EQ(sdo_write(0x2003, 0, 1000, 2), 0);
    for (unsigned i = 0; i < 9U; ++i) {
        advance(1000);
        CHECK(R.can.enabling);
    }
    advance(1000);
    CHECK(!R.can.enabling);
    CHECK_EQ(st(), SO);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    /* A steady 0x0F does not restart it; 0x07 then 0x0F does. */
    CHECK_EQ(cw(0x0F), AB_STATE);
    CHECK(!R.can.enabling);
    CHECK_EQ(count_action(JC_ENABLE), 1);
    CHECK_EQ(cw(0x07), 0);
    CHECK_EQ(cw(0x0F), 0);
    CHECK(R.can.enabling);
    CHECK_EQ(count_action(JC_ENABLE), 2);

    /* The loop stops on its own without a fault: Switch On Disabled, and
     * the application is told to let go. */
    rig_init();
    enable(JOINT_CAN_MODE_PP);
    R.fb.running = false;
    feed();
    CHECK_EQ(st(), SOD);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    clear_log();
    motor_off();
    /* joint_can_local_stop from RTSO / SO / OE / QSA, not from Fault. */
    enable(JOINT_CAN_MODE_PP);
    joint_can_local_stop(&R.can);
    CHECK_EQ(st(), SOD);
    CHECK_EQ(count_action(JC_DISABLE), 0); /* the caller already turned PWM off */
    motor_off();
    CHECK_EQ(cw(0x06), 0);
    joint_can_local_stop(&R.can);
    CHECK_EQ(st(), SOD);
    R.fb.faults = 1UL << 1;
    feed();
    CHECK_EQ(st(), FLT);
    joint_can_local_stop(&R.can);
    CHECK_EQ(st(), FLT);
    CHECK(!joint_can_owns_control(&R.can));

    /* Mode change while enabling: the new mode starts at entry. */
    rig_init();
    confirm();
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(cw(0x0F), 0);
    CHECK_EQ(last_value(JC_ENABLE), 1);
    CHECK_EQ(sdo_write(0x6060, 0, 3, 1), 0);
    clear_log();
    motor_on();
    CHECK_EQ(st(), OE);
    CHECK_EQ(count_action(JC_VELOCITY), 1);
    CHECK_EQ(last_value(JC_VELOCITY), 0);
    CHECK_EQ(RD(0x6061, 0, 1), 3);

    /* Mode change in OE: PP/HM hold, PV starts at 0. */
    rig_init();
    enable(JOINT_CAN_MODE_PP);
    CHECK_EQ(sdo_write(0x6060, 0, 3, 1), 0);
    CHECK_EQ(last_value(JC_VELOCITY), 0);
    CHECK_EQ(sdo_write(0x6060, 0, 6, 1), 0);
    CHECK_EQ(count_action(JC_HOLD), 1);
    CHECK_EQ(sdo_write(0x6060, 0, 1, 1), 0);
    CHECK_EQ(count_action(JC_HOLD), 2);
    R.refuse = 1UL << JC_HOLD;
    CHECK_EQ(sdo_write(0x6060, 0, 6, 1), AB_STATE);
    CHECK_EQ(RD(0x6061, 0, 1), 1);
    R.refuse = 0;

    /* Statusword flags. */
    rig_init();
    confirm();
    R.fb.voltage = false;
    R.fb.warning = true;
    R.fb.current_limited = true;
    R.fb.calibrating = true;
    feed();
    CHECK_EQ(sw(), 0x0040 | 0x0080 | 0x0200 | 0x0800 | 0x4000 | 0x8000);
}

static void test_control_timeout(void)
{
    /* No control word for 0x2003 ms in OE: communication fault. */
    rig_init();
    enable(JOINT_CAN_MODE_PP);
    advance(299);
    CHECK_EQ(st(), OE);
    advance(1);
    CHECK_EQ(st(), FRA);
    CHECK_EQ(count_action(JC_TIMEOUT), 1);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    CHECK_EQ(RD(0x603F, 0, 2), 0x8130);
    CHECK_EQ(RD(0x1001, 0, 1), 0x11);
    const joint_can_frame_t *e = last_sent(0x80U + N);
    CHECK(e != NULL);
    if (e) {
        CHECK_EQ(e->length, 8);
        CHECK_EQ(get16(e->data), 0x8130);
        CHECK_EQ(e->data[2], 0x11);
        CHECK_EQ(get32(e->data + 3), 1UL << 10);
        CHECK_EQ(e->data[7], 0);
    }
    motor_off();
    CHECK_EQ(st(), FLT);

    /* Control words by SDO or RPDO keep it alive and feed the watchdog. */
    rig_init();
    nmt(1, N);
    enable(JOINT_CAN_MODE_PP);
    const uint8_t r1[7] = {0x0F, 0x00, 1, 0, 0, 0, 0};
    for (unsigned i = 0; i < 6U; ++i) {
        advance(250);
        if (i & 1U) { CHECK_EQ(cw(0x0F), 0); } else { rx(0x200U + N, 7, r1); }
    }
    CHECK_EQ(st(), OE);
    CHECK_EQ(count_action(JC_KEEPALIVE), 6);
    CHECK_EQ(count_action(JC_TIMEOUT), 0);
    /* A shorter 0x2003. */
    CHECK_EQ(sdo_write(0x2003, 0, 100, 2), 0);
    CHECK_EQ(cw(0x0F), 0);
    advance(99);
    CHECK_EQ(st(), OE);
    advance(1);
    CHECK_EQ(st(), FRA);

    /* Outside OE there is no deadline. */
    rig_init();
    confirm();
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(cw(0x07), 0);
    advance(5000);
    CHECK_EQ(st(), SO);
    CHECK_EQ(count_action(JC_TIMEOUT), 0);

    /* Bus errors count as a communication fault only while CAN drives the motor. */
    joint_can_transport_fault(&R.can);
    CHECK_EQ(st(), SO);
    CHECK_EQ(count_action(JC_TIMEOUT), 0);
    rig_init();
    enable(JOINT_CAN_MODE_PV);
    joint_can_transport_fault(&R.can);
    CHECK_EQ(st(), FRA);
    CHECK_EQ(count_action(JC_TIMEOUT), 1);
    CHECK_EQ(R.can.error_code, 0x8130);
}

static void test_fault_codes(void)
{
    static const struct { uint32_t faults, power; uint16_t code; uint8_t reg; } table[] = {
        {1UL << 0, 0, 0x2310, 0x03},
        {1UL << 2, 0, 0x2310, 0x03},
        {1UL << 8, 1UL << 2, 0x3210, 0x05},
        {1UL << 8, 1UL << 4, 0x3210, 0x05},
        {1UL << 8, 1UL << 1, 0x3220, 0x05},
        {1UL << 8, 0, 0x3220, 0x05},
        {1UL << 9, 0, 0x4210, 0x09},
        {1UL << 1, 0, 0x7305, 0x01},
        {1UL << 6, 0, 0x5210, 0x81},
        {1UL << 3, 0, 0x5530, 0x81},
        {1UL << 5, 0, 0x8400, 0x01},
        {1UL << 4, 0, 0x8611, 0x01},
        {1UL << 11, 0, 0x8612, 0x01},
        {1UL << 10, 0, 0x8130, 0x11},
        {1UL << 12, 0, 0x6010, 0x81},
        {1UL << 7, 0, 0x1000, 0x81},
        {1UL << 13, 0, 0x1000, 0x01},
        {(1UL << 10) | (1UL << 2), 0, 0x2310, 0x13},
        {(1UL << 4) | (1UL << 1), 0, 0x7305, 0x01},
    };
    for (unsigned i = 0; i < sizeof(table) / sizeof(table[0]); ++i) {
        rig_init();
        R.fb.faults = table[i].faults;
        R.fb.power_flags = table[i].power;
        feed();
        process();
        CHECK_EQ(st(), FLT);
        CHECK_EQ(RD(0x603F, 0, 2), table[i].code);
        CHECK_EQ(RD(0x1001, 0, 1), table[i].reg);
        CHECK_EQ(RD(0x2009, 0, 4), table[i].faults);
        CHECK_EQ(count_sent(0x80U + N), 1);
        const joint_can_frame_t *e = last_sent(0x80U + N);
        if (e) {
            CHECK_EQ(e->length, 8);
            CHECK_EQ(get16(e->data), table[i].code);
            CHECK_EQ(e->data[2], table[i].reg);
            CHECK_EQ(get32(e->data + 3), table[i].faults);
            CHECK_EQ(e->data[7], 0);
        }
        CHECK_EQ(sw() & 0x4FU, 0x08);
    }
}

static void test_fault_reset(void)
{
    rig_init();
    nmt(1, N);
    enable(JOINT_CAN_MODE_PP);
    /* Protection trips while running: Fault Reaction Active, then Fault. */
    R.fb.faults = (1UL << 2) | (1UL << 4);
    feed();
    CHECK_EQ(st(), FRA);
    CHECK_EQ(sw() & 0x4FU, 0x0F);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    CHECK(sw() & 0x2000U); /* PP: following error / stall */
    process();
    CHECK_EQ(count_sent(0x80U + N), 1);
    motor_off();
    CHECK_EQ(st(), FLT);
    CHECK(!joint_can_owns_control(&R.can));
    /* TPDO3 carries 603F and FLT. */
    clear_log();
    advance(100);
    const joint_can_frame_t *t = last_sent(0x380U + N);
    CHECK(t != NULL);
    if (t) {
        CHECK_EQ(get16(t->data), 0x2310);
        CHECK_EQ(get32(t->data + 2), (1UL << 2) | (1UL << 4));
    }
    /* More bits while in Fault: no second EMCY, 603F unchanged. */
    R.fb.faults |= 1UL << 5;
    feed();
    process();
    CHECK_EQ(count_sent(0x80U + N), 0);
    CHECK_EQ(RD(0x603F, 0, 2), 0x2310);
    CHECK_EQ(RD(0x1001, 0, 1), 0x03);

    /* Only Disable Voltage / Quick Stop are accepted in Fault. */
    CHECK_EQ(cw(0x06), AB_STATE);
    CHECK_EQ(cw(0x0F), AB_STATE);
    CHECK_EQ(cw(0x00), 0);
    CHECK_EQ(cw(0x02), 0);
    CHECK_EQ(st(), FLT);

    /* Fault Reset while the cause is still there: refused. */
    R.refuse = 1UL << JC_FAULT_RESET;
    CHECK_EQ(cw(0x80), AB_STATE);
    CHECK_EQ(st(), FLT);
    CHECK_EQ(count_action(JC_FAULT_RESET), 1);
    /* Only a rising edge of bit 7 counts. */
    R.refuse = 0;
    CHECK_EQ(cw(0x80), 0);
    CHECK_EQ(count_action(JC_FAULT_RESET), 1);
    CHECK_EQ(st(), FLT);
    /* Accepted: Switch On Disabled, EMCY with all zeros (firmware resets the MCU). */
    CHECK_EQ(cw(0x00), 0);
    clear_log();
    CHECK_EQ(cw(0x80), 0);
    CHECK_EQ(count_action(JC_FAULT_RESET), 1);
    CHECK_EQ(st(), SOD);
    const joint_can_frame_t *e = last_sent(0x80U + N);
    CHECK(e != NULL);
    if (e) {
        static const uint8_t zero[8];
        CHECK_EQ(e->length, 8);
        CHECK(memcmp(e->data, zero, 8) == 0);
    }
    CHECK_EQ(RD(0x603F, 0, 2), 0);
    CHECK_EQ(RD(0x1001, 0, 1), 0);
    /* Until the reset happens only lower commands pass. */
    feed();
    CHECK_EQ(st(), SOD);
    CHECK_EQ(cw(0x06), AB_STATE);
    CHECK_EQ(cw(0x00), 0);
    /* No reset within 1 s and the bits are still latched: Fault again. */
    clear_log();
    advance(1000);
    CHECK_EQ(st(), FLT);
    CHECK_EQ(count_sent(0x80U + N), 1);

    /* Cause already gone (FLT = 0): the stack clears the fault itself. */
    R.fb.faults = 0;
    feed();
    CHECK_EQ(cw(0x00), 0);
    clear_log();
    CHECK_EQ(cw(0x80), 0);
    CHECK_EQ(count_action(JC_FAULT_RESET), 0);
    CHECK_EQ(st(), SOD);
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(st(), RTSO);

    /* Calibration failure during Enable: Fault. */
    rig_init();
    confirm();
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(cw(0x0F), 0);
    R.fb.calibrating = true;
    R.fb.enabled = R.fb.pwm = true;
    feed();
    clear_log();
    R.fb.faults = 1UL << 3;
    feed();
    CHECK_EQ(st(), FRA);
    CHECK_EQ(count_action(JC_DISABLE), 1);
    motor_off();
    CHECK_EQ(st(), FLT);
    CHECK_EQ(RD(0x603F, 0, 2), 0x5530);

    /* The EMCY queue keeps the newest four while the bus is busy. */
    rig_init();
    R.tx_blocked = true;
    const uint32_t bits[3] = {1UL << 1, 1UL << 5, 1UL << 4};
    for (unsigned i = 0; i < 3U; ++i) {
        R.fb.faults = bits[i];
        feed();
        if (i < 2U) {
            R.fb.faults = 0;
            feed();
            cw_raw(0x00);
            cw_raw(0x80);
            CHECK_EQ(st(), SOD);
        }
    }
    R.tx_blocked = false;
    clear_log();
    process();
    CHECK_EQ(count_sent(0x80U + N), 4);
    unsigned k = 0;
    const uint16_t codes[4] = {0, 0x8400, 0, 0x8611};
    for (unsigned i = 0; i < R.sent_count; ++i) {
        if (R.sent[i].id != 0x80U + N) { continue; }
        if (k < 4U) { CHECK_EQ(get16(R.sent[i].data), codes[k]); }
        ++k;
    }
}

/* ---------------------------------------------------------------- PP */

/* Soft Fault Reset of a lone FLT_COMM (firmware: no MCU reset). The action
 * clears the fault flags at once, so the next feedback shows none and the
 * drive is usable again without the 1 s reset window. */
static void test_soft_fault_reset(void)
{
    rig_init();
    nmt(1, N);
    enable(JOINT_CAN_MODE_PV);
    /* The control words stop: 0x2003 trips, the action latches FLT_COMM. */
    advance(R.can.timeout_ms);
    CHECK_EQ(count_action(JC_TIMEOUT), 1);
    R.fb.faults = 1UL << 10;
    motor_off();
    CHECK_EQ(st(), FLT);
    CHECK_EQ(RD(0x603F, 0, 2), 0x8130);
    CHECK_EQ(cw(0x00), 0);
    CHECK_EQ(cw(0x80), 0);
    CHECK_EQ(count_action(JC_FAULT_RESET), 1);
    CHECK_EQ(st(), SOD);
    R.fb.faults = 0; /* motor_control_clear_comm_fault() ran inside the action */
    feed();
    clear_log();
    advance(10);
    /* No reset window: the next feedback released it, Shutdown works at once. */
    CHECK_EQ(cw(0x06), 0);
    CHECK_EQ(st(), RTSO);
    CHECK_EQ(RD(0x603F, 0, 2), 0);
    CHECK_EQ(RD(0x2009, 0, 4), 0);
}

static void test_profile_position(void)
{
    rig_init();
    enable(JOINT_CAN_MODE_PP);
    CHECK(sw() & 0x0400U); /* holding, settled */

    /* Bit 4 rising edge takes 0x607A; 90 deg = 40960 counts. */
    CHECK_EQ(sdo_write(0x607A, 0, 90000, 4), 0);
    CHECK_EQ(count_action(JC_POSITION), 0);
    CHECK_EQ(cw(0x1F), 0);
    CHECK_EQ(count_action(JC_POSITION), 1);
    CHECK_EQ(last_value(JC_POSITION), 40960);
    CHECK(sw() & 0x1000U);    /* set-point acknowledged */
    CHECK(!(sw() & 0x0400U)); /* the new target is not reached yet */
    CHECK_EQ(cw(0x1F), 0);    /* no edge: nothing new */
    CHECK_EQ(count_action(JC_POSITION), 1);
    CHECK_EQ(cw(0x0F), 0);
    CHECK(!(sw() & 0x1000U));
    R.fb.reached = false;
    feed();
    CHECK(!(sw() & 0x0400U));

    /* While moving, a set-point without bit 5 waits in the single buffer. */
    CHECK_EQ(sdo_write(0x607A, 0, 180000, 4), 0);
    CHECK_EQ(cw(0x1F), 0);
    CHECK_EQ(count_action(JC_POSITION), 1);
    CHECK(sw() & 0x1000U);
    CHECK_EQ(cw(0x0F), 0);
    CHECK(sw() & 0x1000U); /* buffer full */
    CHECK_EQ(sdo_write(0x607A, 0, 270000, 4), 0);
    CHECK_EQ(cw(0x1F), 0); /* ignored */
    CHECK_EQ(cw(0x0F), 0);
    CHECK_EQ(count_action(JC_POSITION), 1);
    /* Target reached: the buffered set-point starts. */
    R.fb.reached = true;
    feed();
    CHECK_EQ(count_action(JC_POSITION), 2);
    CHECK_EQ(last_value(JC_POSITION), 81920);
    CHECK(!(sw() & 0x1000U));
    CHECK(!(sw() & 0x0400U));
    R.fb.reached = false;
    feed();
    R.fb.reached = true;
    feed();
    CHECK(sw() & 0x0400U);
    CHECK_EQ(count_action(JC_POSITION), 2);

    /* Bit 5: immediate, even while moving. */
    R.fb.reached = false;
    feed();
    CHECK_EQ(sdo_write(0x607A, 0, 0, 4), 0);
    CHECK_EQ(cw(0x3F), 0);
    CHECK_EQ(last_value(JC_POSITION), 0);
    CHECK_EQ(cw(0x2F), 0);
    /* Bit 6: relative to the preceding target. */
    CHECK_EQ(sdo_write(0x607A, 0, 45000, 4), 0);
    CHECK_EQ(cw(0x7F), 0);
    CHECK_EQ(last_value(JC_POSITION), 20480);
    CHECK_EQ(cw(0x6F), 0);
    CHECK_EQ(cw(0x7F), 0);
    CHECK_EQ(last_value(JC_POSITION), 40960);
    CHECK_EQ(cw(0x2F), 0);
    /* Relative to a buffered set-point. */
    CHECK_EQ(sdo_write(0x607A, 0, 90000, 4), 0);
    CHECK_EQ(cw(0x1F), 0); /* buffered: 90 deg */
    CHECK_EQ(cw(0x0F), 0);
    unsigned moves = count_action(JC_POSITION);
    R.fb.reached = true;
    feed();
    CHECK_EQ(count_action(JC_POSITION), moves + 1U);
    CHECK_EQ(last_value(JC_POSITION), 40960);

    /* Bit 8 halt: hold here; a set-point while halted waits for release. */
    clear_log();
    CHECK_EQ(cw(0x10F), 0);
    CHECK_EQ(count_action(JC_HOLD), 1);
    CHECK_EQ(sdo_write(0x607A, 0, 180000, 4), 0);
    CHECK_EQ(cw(0x11F), 0);
    CHECK_EQ(count_action(JC_POSITION), 0);
    CHECK(sw() & 0x1000U);
    CHECK_EQ(cw(0x10F), 0);
    CHECK_EQ(cw(0x0F), 0);
    CHECK_EQ(count_action(JC_POSITION), 1);
    CHECK_EQ(last_value(JC_POSITION), 81920);
    R.refuse = 1UL << JC_HOLD;
    CHECK_EQ(cw(0x10F), AB_STATE);
    R.refuse = 0;
    CHECK_EQ(cw(0x0F), 0);

    /* Soft limits clamp the target and raise bit 11. */
    R.fb.limits_enabled = true;
    R.fb.limit_min_counts = -163840;
    R.fb.limit_max_counts = 163840;
    feed();
    CHECK_EQ(sdo_write(0x607A, 0, 720000, 4), 0);
    CHECK_EQ(cw(0x3F), 0);
    CHECK_EQ(last_value(JC_POSITION), 163840);
    CHECK(sw() & 0x0800U);
    CHECK_EQ(cw(0x2F), 0);
    CHECK_EQ(sdo_write(0x607A, 0, (uint32_t)-720000, 4), 0);
    CHECK_EQ(cw(0x3F), 0);
    CHECK_EQ(last_value(JC_POSITION), -163840);
    CHECK_EQ(cw(0x2F), 0);
    CHECK_EQ(sdo_write(0x607A, 0, 0, 4), 0);
    CHECK_EQ(cw(0x3F), 0);
    CHECK(!(sw() & 0x0800U));
    CHECK_EQ(cw(0x2F), 0);
    /* Without PLIM the motor target range (1e9 counts) still applies. */
    R.fb.limits_enabled = false;
    feed();
    CHECK_EQ(sdo_write(0x607A, 0, 2000000000, 4), 0);
    CHECK_EQ(cw(0x3F), 0);
    CHECK_EQ(last_value(JC_POSITION), 910222222);
    CHECK(!(sw() & 0x0800U));
    CHECK_EQ(cw(0x2F), 0);
    CHECK_EQ(cw(0x7F), 0);
    CHECK_EQ(last_value(JC_POSITION), 1000000000);
    CHECK(sw() & 0x0800U);
    CHECK_EQ(cw(0x2F), 0);

    /* A refused move. */
    R.refuse = 1UL << JC_POSITION;
    CHECK_EQ(cw(0x3F), AB_STATE);
    R.refuse = 0;
    CHECK_EQ(st(), OE);

    /* 0x6062 shows the loop target while running. */
    R.fb.position_target_counts = 40960;
    feed();
    CHECK_EQ(RD(0x6062, 0, 4), 90000);
}

/* ---------------------------------------------------------------- PV */

static void test_profile_velocity(void)
{
    rig_init();
    enable(JOINT_CAN_MODE_PV);
    CHECK_EQ(count_action(JC_VELOCITY), 0); /* entry: 0 already commanded */
    CHECK_EQ(sw() & 0x1C00U, 0x1400);       /* at target, speed 0 */

    /* 0x60FF in output 0.001 deg/s: 60 deg/s = 10 rpm output = 100 rpm motor. */
    CHECK_EQ(sdo_write(0x60FF, 0, 60000, 4), 0);
    CHECK_EQ(last_value(JC_VELOCITY), 100000);
    CHECK_EQ(sdo_write(0x60FF, 0, 60000, 4), 0);
    CHECK_EQ(count_action(JC_VELOCITY), 1); /* unchanged: not repeated */
    R.fb.speed_mrpm = 50000;
    feed();
    CHECK_EQ(sw() & 0x1C00U, 0);
    R.fb.speed_mrpm = 95000;
    feed();
    CHECK_EQ(sw() & 0x1C00U, 0x0400);
    CHECK_EQ(RD(0x606C, 0, 4), 57000);

    /* Bit 8 halt: speed target 0 until released. */
    CHECK_EQ(cw(0x10F), 0);
    CHECK_EQ(last_value(JC_VELOCITY), 0);
    CHECK_EQ(sdo_write(0x60FF, 0, 120000, 4), 0);
    CHECK_EQ(last_value(JC_VELOCITY), 0);
    CHECK_EQ(cw(0x0F), 0);
    CHECK_EQ(last_value(JC_VELOCITY), 200000);

    /* Below 10 rpm at the motor: runs as 0, bit 11. */
    CHECK_EQ(sdo_write(0x60FF, 0, 3000, 4), 0);
    CHECK_EQ(last_value(JC_VELOCITY), 0);
    CHECK(sw() & 0x0800U);
    CHECK_EQ(sdo_write(0x60FF, 0, 6000, 4), 0);
    CHECK_EQ(last_value(JC_VELOCITY), 10000);
    CHECK(!(sw() & 0x0800U));
    /* Above RMAX: clamped, bit 11. */
    CHECK_EQ(sdo_write(0x60FF, 0, 2000000, 4), 0);
    CHECK_EQ(last_value(JC_VELOCITY), 3000000);
    CHECK(sw() & 0x0800U);
    CHECK_EQ(sdo_write(0x60FF, 0, (uint32_t)-2000000, 4), 0);
    CHECK_EQ(last_value(JC_VELOCITY), -3000000);
    CHECK_EQ(sdo_write(0x60FF, 0, 0, 4), 0);
    CHECK_EQ(last_value(JC_VELOCITY), 0);
    CHECK(!(sw() & 0x0800U));
    /* Speed zero bit 12 follows the actual speed. */
    R.fb.speed_mrpm = -10000;
    feed();
    CHECK(sw() & 0x1000U);
    R.fb.speed_mrpm = -10001;
    feed();
    CHECK(!(sw() & 0x1000U));

    /* RPDO2 drives PV. */
    nmt(1, N);
    const uint8_t r2[6] = {0x0F, 0x00, 0xA0, 0x15, 0xFF, 0xFF}; /* -60000 */
    rx(0x300U + N, 6, r2);
    CHECK_EQ(last_value(JC_VELOCITY), -100000);
    CHECK_EQ(st(), OE);

    /* A refused speed. */
    R.refuse = 1UL << JC_VELOCITY;
    CHECK_EQ(sdo_write(0x60FF, 0, 120000, 4), AB_STATE);
    R.refuse = 0;
}

/* ---------------------------------------------------------------- HM */

static void test_homing(void)
{
    rig_init();
    R.fb.position_counts = 40960;
    enable(JOINT_CAN_MODE_HM);
    CHECK_EQ(RD(0x6098, 0, 1), 37);
    CHECK_EQ(sw() & 0x3400U, 0x0400); /* idle: target reached, not homed */

    /* Bit 4 rising: wait for |speed| < 1 rpm, then set position 0. */
    R.fb.speed_mrpm = 5000;
    feed();
    CHECK_EQ(cw(0x1F), 0);
    CHECK_EQ(sw() & 0x3400U, 0);
    feed();
    CHECK_EQ(count_action(JC_HOME), 0);
    R.fb.speed_mrpm = -999;
    feed();
    CHECK_EQ(count_action(JC_HOME), 1);
    CHECK_EQ(sw() & 0x3400U, 0x1400);
    R.fb.position_counts = 0;
    feed();
    CHECK_EQ(RD(0x6064, 0, 4), 0);
    CHECK_EQ(count_action(JC_HOME), 1);

    /* Method 35 does the same. A refusal (e.g. PLIM on) is a homing error. */
    CHECK_EQ(sdo_write(0x6098, 0, 35, 1), 0);
    CHECK_EQ(cw(0x0F), 0);
    CHECK_EQ(sw() & 0x3400U, 0x1400); /* homing attained stays until the next start */
    R.refuse = 1UL << JC_HOME;
    CHECK_EQ(cw(0x1F), 0);
    feed();
    CHECK_EQ(sw() & 0x3400U, 0x2400);
    R.refuse = 0;

    /* Speed never settles: error after 2 s. */
    CHECK_EQ(cw(0x0F), 0);
    R.fb.speed_mrpm = 50000;
    CHECK_EQ(cw(0x1F), 0);
    for (unsigned i = 0; i < 7U; ++i) {
        advance(250);
        CHECK_EQ(cw(0x1F), 0);
        CHECK_EQ(sw() & 0x3400U, 0);
    }
    advance(250);
    CHECK_EQ(sw() & 0x3400U, 0x2400);
    CHECK_EQ(cw(0x0F), 0);

    /* Halt or dropping bit 4 cancels a homing that has not finished. */
    unsigned homes = count_action(JC_HOME);
    CHECK_EQ(cw(0x1F), 0);
    CHECK_EQ(cw(0x11F), 0);
    R.fb.speed_mrpm = 0;
    feed();
    CHECK_EQ(count_action(JC_HOME), homes);
    CHECK_EQ(cw(0x0F), 0);
    R.fb.speed_mrpm = 50000;
    feed();
    CHECK_EQ(cw(0x1F), 0);
    CHECK_EQ(cw(0x0F), 0);
    R.fb.speed_mrpm = 0;
    feed();
    CHECK_EQ(count_action(JC_HOME), homes);
    CHECK_EQ(sw() & 0x3400U, 0x0400);

    /* Homing is not started outside HM. */
    CHECK_EQ(sdo_write(0x6060, 0, 1, 1), 0);
    CHECK_EQ(cw(0x1F), 0);
    feed();
    CHECK_EQ(count_action(JC_HOME), homes);
}

void test_canopen(void)
{
    test_bootup_heartbeat();
    test_nmt();
    test_nmt_stops_drive();
    test_arm_link();
    test_sdo();
    test_text_channel();
    test_objects_read();
    test_objects_write();
    test_pdo();
    test_states();
    test_control_timeout();
    test_fault_codes();
    test_fault_reset();
    test_soft_fault_reset();
    test_profile_position();
    test_profile_velocity();
    test_homing();
}
