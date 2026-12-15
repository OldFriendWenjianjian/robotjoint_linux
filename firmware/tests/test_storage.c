/* Parameter, calibration and position stores against a NOR-flash mock:
 * erase sets 0xFF, programming may only clear bits of erased doublewords. */
#include "test.h"
#include "parameter_store.h"
#include "calibration_store.h"
#include "position_store.h"
#include "flash_layout.h"
#include "storage_crc.h"
#include <stddef.h>
#include <string.h>

typedef struct {
    uint8_t page[2][2048];
    unsigned erases, programs;
    bool fail_program_after; /* program fails once programs reaches limit */
    unsigned program_limit;
} flash_mock_t;

static void flash_reset(flash_mock_t *m)
{
    memset(m, 0, sizeof(*m));
    memset(m->page, 0xFF, sizeof(m->page));
}

static bool mock_erase(void *context, unsigned slot)
{
    flash_mock_t *m = context;
    if (slot > 1U) { return false; }
    memset(m->page[slot], 0xFF, sizeof(m->page[slot]));
    ++m->erases;
    return true;
}

static bool mock_program_bytes(flash_mock_t *m, unsigned slot, unsigned offset, const uint32_t *words)
{
    if (slot > 1U || offset + 8U > sizeof(m->page[0]) || (offset & 7U)) { return false; }
    if (m->fail_program_after && m->programs >= m->program_limit) { return false; }
    uint8_t *target = m->page[slot] + offset;
    for (unsigned i = 0; i < 8U; ++i) {
        if (target[i] != 0xFFU) { return false; } /* doubleword already programmed */
    }
    memcpy(target, words, 8U);
    ++m->programs;
    return true;
}

static bool param_read(void *context, unsigned slot, parameter_record_t *r)
{
    flash_mock_t *m = context;
    if (slot > 1U) { return false; }
    memcpy(r, m->page[slot], sizeof(*r));
    return true;
}

static bool param_program(void *context, unsigned slot, unsigned offset, const uint32_t *words)
{
    return mock_program_bytes(context, slot, offset, words);
}

static bool cal_read(void *context, unsigned slot, calibration_record_t *r)
{
    flash_mock_t *m = context;
    if (slot > 1U) { return false; }
    memcpy(r, m->page[slot], sizeof(*r));
    return true;
}

static bool pos_read(void *context, unsigned page, unsigned index, position_record_t *r)
{
    flash_mock_t *m = context;
    if (page > 1U || index >= POSITION_RECORDS_PER_PAGE) { return false; }
    memcpy(r, m->page[page] + index * sizeof(*r), sizeof(*r));
    return true;
}

static parameter_data_t default_parameters(motor_type_t motor)
{
    parameter_data_t d = {0};
    d.binding = 0x03010000UL | MOTOR_CURRENT_SENSE_SHUNT_UOHM;
    d.uid[0] = 0x0041003FUL; d.uid[1] = 0x53315010UL; d.uid[2] = 0x20353839UL;
    d.motor = (uint16_t)motor;
    d.loops = (motor_loop_config_t)MOTOR_LOOP_CONFIG_DEFAULT;
    d.current = (motor_current_config_t)MOTOR_CURRENT_CONFIG_DEFAULT;
    d.position_speed = motor_default_position_speed(motor);
    d.voltage_limit = MOTOR_VOLTAGE_LIMIT_DEFAULT_PERMILLE;
    d.start_modulation = MOTOR_SPEED_START_MOD_DEFAULT_PERMILLE;
    d.position_min = -MOTOR_POSITION_TARGET_LIMIT_COUNTS;
    d.position_max = MOTOR_POSITION_TARGET_LIMIT_COUNTS;
    d.hold = motor_default_position_hold(motor);
    return d;
}

static void test_crc32(void)
{
    CHECK_EQ(storage_crc32("123456789", 9), 0xCBF43926UL);
    CHECK_EQ(storage_crc32("", 0), 0);
}

static void test_layout(void)
{
    CHECK_EQ(FLASH_POSITION_BASE, 0x0807A000UL);
    CHECK_EQ(FLASH_PARAMETER_BASE, 0x0807B000UL);
    CHECK_EQ(FLASH_CALIBRATION_BASE, 0x0807C000UL);
    CHECK_EQ(FLASH_BANK2_ADDRESS(FLASH_STORAGE_LAST_PAGE + 1U), FLASH_RESERVED_BASE);
    CHECK_EQ(FLASH_RESERVED_END - FLASH_RESERVED_BASE, 6UL * FLASH_PAGE_BYTES);
    CHECK(sizeof(parameter_record_t) <= FLASH_PAGE_BYTES);
    CHECK(sizeof(calibration_record_t) <= FLASH_PAGE_BYTES);
    CHECK(POSITION_RECORDS_PER_PAGE * sizeof(position_record_t) <= FLASH_PAGE_BYTES);
}

static void test_parameter_validation(void)
{
    parameter_data_t d = default_parameters(MOTOR_TYPE_68_6);
    CHECK(parameter_data_valid(&d));
    CHECK(!parameter_data_valid(NULL));

    parameter_data_t bad = d; bad.motor = 5; CHECK(!parameter_data_valid(&bad));
    bad = d; bad.motor = 0; CHECK(!parameter_data_valid(&bad));
    bad = d; bad.flags = 16; CHECK(!parameter_data_valid(&bad));
    bad = d; bad.flags = PARAMETER_FLAG_FULL_CURRENT; CHECK(parameter_data_valid(&bad));
    bad = d; bad.reserved0 = 1; CHECK(!parameter_data_valid(&bad));
    bad = d; bad.loops.speed_window_ms = 30; CHECK(!parameter_data_valid(&bad));
    bad = d; bad.current.peak_ma = 100; CHECK(!parameter_data_valid(&bad));
    bad = d; bad.hold.damping_ma_rpm = 0; CHECK(!parameter_data_valid(&bad));
    /* PVEL / VLIM bounds follow the model and PERF. */
    bad = d; bad.position_speed = 2501; CHECK(!parameter_data_valid(&bad));
    bad = d; bad.position_speed = 0; CHECK(!parameter_data_valid(&bad));
    bad = d; bad.flags = PARAMETER_FLAG_PERFORMANCE; bad.position_speed = 3570;
    CHECK(parameter_data_valid(&bad));
    bad.motor = MOTOR_TYPE_100_6; CHECK(!parameter_data_valid(&bad));
    bad.position_speed = 3020; CHECK(parameter_data_valid(&bad));
    bad = d; bad.voltage_limit = 1001; CHECK(!parameter_data_valid(&bad));
    bad.flags = PARAMETER_FLAG_PERFORMANCE; CHECK(parameter_data_valid(&bad));
    bad.voltage_limit = 1155; CHECK(!parameter_data_valid(&bad));
    bad.motor = MOTOR_TYPE_100_36; bad.voltage_limit = 1350; CHECK(parameter_data_valid(&bad));
    bad = d; bad.voltage_limit = 19; CHECK(!parameter_data_valid(&bad));
    bad = d; bad.start_modulation = 39; CHECK(!parameter_data_valid(&bad));
    bad = d; bad.start_modulation = 201; CHECK(!parameter_data_valid(&bad));
    /* Enabled limits must be ordered and include zero. */
    bad = d; bad.flags = PARAMETER_FLAG_LIMITS; bad.position_min = -10; bad.position_max = 10;
    CHECK(parameter_data_valid(&bad));
    bad.position_min = 5; CHECK(!parameter_data_valid(&bad));
    bad = d; bad.position_min = 10; bad.position_max = 10; CHECK(!parameter_data_valid(&bad));
}

static void test_parameter_store(void)
{
    static flash_mock_t m;
    flash_reset(&m);
    const parameter_io_t io = {&m, param_read, mock_erase, param_program};
    parameter_record_t r;

    CHECK(!parameter_store_read(&io, &r)); /* erased flash = no parameters */

    parameter_data_t d = default_parameters(MOTOR_TYPE_68_6);
    CHECK(parameter_store_write(&io, &d));
    CHECK(parameter_store_read(&io, &r));
    CHECK_EQ(r.sequence, 1);
    CHECK_EQ(r.version, 1);
    CHECK(memcmp(&r.data, &d, sizeof(d)) == 0);
    CHECK(parameter_record_valid(&r));

    /* Identical data is not rewritten (no erase, no wear). */
    unsigned erases = m.erases;
    CHECK(parameter_store_write(&io, &d));
    CHECK_EQ(m.erases, erases);

    /* A change goes to the other slot with the next sequence. */
    parameter_data_t d2 = d;
    d2.loops.speed_kp = 3000;
    CHECK(parameter_store_write(&io, &d2));
    CHECK(parameter_store_read(&io, &r));
    CHECK_EQ(r.sequence, 2);
    CHECK_EQ(r.data.loops.speed_kp, 3000);

    /* A corrupted newest slot falls back to the older complete record. */
    unsigned newest_slot = ((parameter_record_t *)m.page[1])->sequence == 2U ? 1U : 0U;
    m.page[newest_slot][20] ^= 0x40U;
    CHECK(parameter_store_read(&io, &r));
    CHECK_EQ(r.sequence, 1);
    CHECK_EQ(r.data.loops.speed_kp, 2500);

    /* A torn write without the commit doubleword is ignored. */
    flash_reset(&m);
    m.fail_program_after = true;
    m.program_limit = (unsigned)(offsetof(parameter_record_t, commit) / 8U);
    CHECK(!parameter_store_write(&io, &d));
    CHECK(!parameter_store_read(&io, &r));

    /* Invalid data is never written. */
    flash_reset(&m);
    parameter_data_t bad = d;
    bad.motor = 9;
    CHECK(!parameter_store_write(&io, &bad));
    CHECK_EQ(m.erases, 0);

    /* Another record version is treated as absent. */
    flash_reset(&m);
    CHECK(parameter_store_write(&io, &d));
    parameter_record_t *stored = (parameter_record_t *)m.page[0];
    parameter_record_t copy = *stored;
    copy.version = 2U;
    copy.crc = storage_crc32(&copy, offsetof(parameter_record_t, crc));
    CHECK(!parameter_record_valid(&copy));
}

static void test_calibration_store(void)
{
    static flash_mock_t m;
    flash_reset(&m);
    const calibration_io_t io = {&m, cal_read, mock_erase, param_program};
    calibration_record_t r;
    CHECK(!calibration_store_read(&io, &r));

    calibration_data_t d = {0};
    d.binding = 0x02000000UL | MOTOR_CURRENT_SENSE_SHUNT_UOHM;
    d.uid[0] = 1; d.uid[1] = 2; d.uid[2] = 3;
    d.motor_type = MOTOR_TYPE_68_36; d.poles = 13; d.zero = 12345;
    d.direction = MOTOR_ENCODER_DIRECTION; d.valid = 1;
    CHECK(calibration_store_write(&io, &d));
    CHECK(calibration_store_read(&io, &r));
    CHECK_EQ(r.sequence, 1);
    CHECK_EQ(r.data.zero, 12345);
    CHECK(calibration_record_valid(&r));

    calibration_data_t cleared = d; /* CALCLEAR writes a tombstone */
    cleared.valid = 0; cleared.zero = 0;
    CHECK(calibration_store_write(&io, &cleared));
    CHECK(calibration_store_read(&io, &r));
    CHECK_EQ(r.sequence, 2);
    CHECK_EQ(r.data.valid, 0);

    calibration_data_t bad = d;
    bad.zero = 16384;
    CHECK(!calibration_store_write(&io, &bad));
    bad = d; bad.valid = 2;
    CHECK(!calibration_store_write(&io, &bad));

    /* Bit rot in the newest record is detected by CRC. */
    unsigned newest_slot = ((calibration_record_t *)m.page[1])->sequence == 2U ? 1U : 0U;
    m.page[newest_slot][offsetof(calibration_record_t, data) + 2U] ^= 1U;
    CHECK(calibration_store_read(&io, &r));
    CHECK_EQ(r.sequence, 1);
    CHECK_EQ(r.data.valid, 1);
}

static position_record_t position_sample(int64_t counts, uint16_t raw, uint32_t flags)
{
    position_record_t r = {0};
    r.counts = counts; r.raw = raw; r.motor = MOTOR_TYPE_68_36; r.direction = -1;
    r.uid[0] = 1; r.uid[1] = 2; r.uid[2] = 3; r.flags = flags;
    return r;
}

static void test_position_store(void)
{
    static flash_mock_t m;
    flash_reset(&m);
    const position_io_t io = {&m, pos_read, mock_erase, param_program};
    const uint32_t uid[3] = {1, 2, 3};
    position_store_t s;
    int64_t restored = 0;

    position_store_scan(&s, &io);
    CHECK(!s.present);

    position_record_t rec = position_sample(100000, 4000, 0);
    CHECK(position_store_prepare(&s));
    CHECK(position_store_append(&s, &rec));
    position_store_scan(&s, &io);
    CHECK(s.present); CHECK(s.valid);
    CHECK_EQ(s.latest.counts, 100000);
    CHECK_EQ(s.latest.sequence, 1);

    /* Restore: direction -1, raw moved +10 counts -> position -10. */
    CHECK(position_store_restore(&s.latest, uid, MOTOR_TYPE_68_36, -1, 4010, &restored));
    CHECK_EQ(restored, 99990);
    CHECK(position_store_restore(&s.latest, uid, MOTOR_TYPE_68_36, -1, 4000, &restored));
    CHECK_EQ(restored, 100000);
    /* Wrap across the encoder zero. */
    rec = position_sample(0, 16380, 0);
    CHECK(position_store_append(&s, &rec));
    CHECK(position_store_restore(&s.latest, uid, MOTOR_TYPE_68_36, -1, 4, &restored));
    CHECK_EQ(restored, -8);
    /* Mismatches are rejected. */
    const uint32_t other_uid[3] = {1, 2, 4};
    CHECK(!position_store_restore(&s.latest, other_uid, MOTOR_TYPE_68_36, -1, 4, &restored));
    CHECK(!position_store_restore(&s.latest, uid, MOTOR_TYPE_68_6, -1, 4, &restored));
    CHECK(!position_store_restore(&s.latest, uid, MOTOR_TYPE_68_36, 1, 4, &restored));
    CHECK(!position_store_restore(&s.latest, uid, MOTOR_TYPE_68_36, -1, 16380 - 8192, &restored));
    /* A DIRTY marker (motion started, not settled) never restores. */
    rec = position_sample(0, 16380, POSITION_FLAG_DIRTY);
    CHECK(position_store_append(&s, &rec));
    CHECK(!position_store_restore(&s.latest, uid, MOTOR_TYPE_68_36, -1, 16380, &restored));

    /* Filling the page moves the journal to the other page with a copy. */
    for (int i = 0; i < 40; ++i) {
        rec = position_sample(1000 + i, 100, 0);
        CHECK(position_store_prepare(&s));
        CHECK(position_store_append(&s, &rec));
    }
    position_store_scan(&s, &io);
    CHECK(s.present); CHECK(s.valid);
    CHECK_EQ(s.latest.counts, 1039);
    CHECK(m.erases >= 1U);

    /* A torn record at the tail invalidates the journal (never an older angle). */
    position_store_scan(&s, &io);
    unsigned page = s.page, index = s.next;
    memset(m.page[page] + index * sizeof(position_record_t), 0x00, 16);
    position_store_scan(&s, &io);
    CHECK(s.present);
    CHECK(!s.valid);
}

void test_storage(void)
{
    test_crc32();
    test_layout();
    test_parameter_validation();
    test_parameter_store();
    test_calibration_store();
    test_position_store();
}
