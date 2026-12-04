/* RS485 framing: A5 5A node type seqLE lenLE payload CRC16-Modbus(node..payload). */
#include "test.h"
#include "joint_rs485.h"
#include <string.h>

static uint16_t build_frame(uint8_t *out, uint8_t node, uint8_t type, uint16_t seq,
                            const char *text)
{
    uint16_t n = (uint16_t)strlen(text);
    out[0] = 0xA5; out[1] = 0x5A; out[2] = node; out[3] = type;
    out[4] = (uint8_t)seq; out[5] = (uint8_t)(seq >> 8);
    out[6] = (uint8_t)n; out[7] = (uint8_t)(n >> 8);
    memcpy(out + 8, text, n);
    uint16_t crc = joint_rs485_crc(out + 2, (uint16_t)(n + 6U));
    out[8 + n] = (uint8_t)crc;
    out[9 + n] = (uint8_t)(crc >> 8);
    return (uint16_t)(n + 10U);
}

static void feed(joint_rs485_t *s, const uint8_t *data, uint16_t size, uint32_t now)
{
    for (uint16_t i = 0; i < size; ++i) { joint_rs485_receive(s, data[i], now); }
}

static void test_crc(void)
{
    /* CRC-16/MODBUS check value. */
    CHECK_EQ(joint_rs485_crc((const uint8_t *)"123456789", 9), 0x4B37);
    CHECK_EQ(joint_rs485_crc((const uint8_t *)"", 0), 0xFFFF);
}

static void test_request_and_reply(void)
{
    joint_rs485_t s;
    uint8_t frame[80];
    char text[RS485_COMMAND_MAX + 1U];
    joint_rs485_init(&s, 1);
    uint16_t n = build_frame(frame, 1, 1, 0x1234, "TELEM");
    feed(&s, frame, n, 10);
    CHECK(s.ready);
    CHECK(joint_rs485_command(&s, text));
    CHECK(strcmp(text, "TELEM") == 0);
    CHECK_EQ(s.sequence, 0x1234);
    CHECK(s.collecting);
    CHECK(!joint_rs485_command(&s, text));

    /* Bytes arriving while a reply is collected are ignored. */
    feed(&s, frame, n, 11);
    CHECK(!s.ready);

    const char *reply = "OK STOP PWM OFF\r\n";
    for (const char *p = reply; *p; ++p) { joint_rs485_putc(&s, (uint8_t)*p); }
    joint_rs485_finish(&s);
    uint16_t len = (uint16_t)strlen(reply);
    CHECK(!s.collecting);
    CHECK_EQ(s.tx_size, len + 10U);
    CHECK_EQ(s.tx[0], 0xA5);
    CHECK_EQ(s.tx[1], 0x5A);
    CHECK_EQ(s.tx[2], 1);
    CHECK_EQ(s.tx[3], 2);
    CHECK_EQ(s.tx[4] | (s.tx[5] << 8), 0x1234);
    CHECK_EQ(s.tx[6] | (s.tx[7] << 8), len);
    CHECK(memcmp(s.tx + 8, reply, len) == 0);
    uint16_t crc = joint_rs485_crc(s.tx + 2, (uint16_t)(len + 6U));
    CHECK_EQ(s.tx[8 + len], (uint8_t)crc);
    CHECK_EQ(s.tx[9 + len], (uint8_t)(crc >> 8));
    /* putc outside a request is dropped. */
    joint_rs485_putc(&s, 'X');
    CHECK_EQ(s.payload_size, len);
}

static void test_rejections(void)
{
    joint_rs485_t s;
    uint8_t frame[80];
    uint16_t n;

    joint_rs485_init(&s, 1);
    n = build_frame(frame, 2, 1, 1, "INFO"); /* other node */
    feed(&s, frame, n, 0);
    CHECK(!s.ready);

    n = build_frame(frame, 1, 2, 1, "INFO"); /* reply type, not a request */
    feed(&s, frame, n, 0);
    CHECK(!s.ready);

    n = build_frame(frame, 1, 1, 1, "INFO");
    frame[n - 1] ^= 0x01U; /* corrupt CRC */
    feed(&s, frame, n, 0);
    CHECK(!s.ready);

    n = build_frame(frame, 1, 1, 1, "IN\tFO"); /* control character */
    feed(&s, frame, n, 0);
    CHECK(!s.ready);

    /* Length 0 and above 63 are rejected without waiting for a payload. */
    uint8_t empty[10] = {0xA5, 0x5A, 1, 1, 0, 0, 0, 0, 0, 0};
    feed(&s, empty, 8, 0);
    CHECK_EQ(s.rx_size, 0);
    uint8_t big[8] = {0xA5, 0x5A, 1, 1, 0, 0, 64, 0};
    feed(&s, big, 8, 0);
    CHECK_EQ(s.rx_size, 0);

    /* Noise and a repeated A5 before the header resynchronise. */
    uint8_t noisy[96] = {0x00, 0x13, 0xA5};
    n = build_frame(noisy + 3, 1, 1, 7, "STOP");
    feed(&s, noisy, (uint16_t)(n + 3U), 0);
    CHECK(s.ready);
    char text[RS485_COMMAND_MAX + 1U];
    CHECK(joint_rs485_command(&s, text));
    CHECK(strcmp(text, "STOP") == 0);
    joint_rs485_finish(&s);
    s.tx_size = 0;

    /* A gap over 100 ms drops a partial frame. */
    n = build_frame(frame, 1, 1, 8, "PING");
    feed(&s, frame, 5, 1000);
    feed(&s, frame + 5, (uint16_t)(n - 5U), 1200);
    CHECK(!s.ready);
    feed(&s, frame, n, 1300);
    CHECK(s.ready);
}

static void test_overflow(void)
{
    joint_rs485_t s;
    uint8_t frame[80];
    char text[RS485_COMMAND_MAX + 1U];
    joint_rs485_init(&s, 5);
    uint16_t n = build_frame(frame, 5, 1, 3, "CPUFAULT");
    feed(&s, frame, n, 0);
    CHECK(joint_rs485_command(&s, text));
    for (unsigned i = 0; i < RS485_PAYLOAD_MAX + 5U; ++i) { joint_rs485_putc(&s, 'A'); }
    joint_rs485_finish(&s);
    const char *error = "ERR RESPONSE OVERFLOW\r\n";
    CHECK_EQ(s.tx[6] | (s.tx[7] << 8), strlen(error));
    CHECK(memcmp(s.tx + 8, error, strlen(error)) == 0);
}

void test_rs485(void)
{
    test_crc();
    test_request_and_reply();
    test_rejections();
    test_overflow();
}
