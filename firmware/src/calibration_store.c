#include "calibration_store.h"
#include "storage_crc.h"
#include <stddef.h>
#include <string.h>

#define CAL_MAGIC 0x43434F46UL /* "FOCC" */
#define CAL_COMMIT 0x3D95A6C1UL
_Static_assert(sizeof(calibration_record_t) == 64U, "Flash record must be 64 bytes");
bool calibration_record_valid(const calibration_record_t *r)
{
    return r->magic == CAL_MAGIC && r->version == 1U && r->reserved == 0U && r->padding == 0U &&
        r->data.valid <= 1U && (!r->data.valid || r->data.zero < 16384U) &&
        r->commit == CAL_COMMIT && r->commit_inverse == (uint32_t)~CAL_COMMIT &&
        r->crc == storage_crc32(r, offsetof(calibration_record_t, crc));
}
static int newest(const calibration_io_t *io, calibration_record_t records[2])
{
    bool a = io->read(io->context, 0, &records[0]) && calibration_record_valid(&records[0]);
    bool b = io->read(io->context, 1, &records[1]) && calibration_record_valid(&records[1]);
    if (!a) { return b ? 1 : -1; }
    if (!b) { return 0; }
    uint32_t delta = records[1].sequence - records[0].sequence;
    return delta && delta < 0x80000000UL ? 1 : 0;
}
bool calibration_store_read(const calibration_io_t *io, calibration_record_t *r)
{
    calibration_record_t records[2];
    int slot = newest(io, records);
    if (slot < 0) { return false; }
    *r = records[slot];
    return true;
}
bool calibration_store_write(const calibration_io_t *io, const calibration_data_t *data)
{
    if (!data || data->valid > 1U || (data->valid && data->zero >= 16384U)) { return false; }
    calibration_record_t records[2], r = {0}, check;
    int old = newest(io, records);
    if (old >= 0 && !memcmp(&records[old].data, data, sizeof(*data))) { return true; }
    unsigned slot = old == 0 ? 1U : 0U;
    r.magic = CAL_MAGIC; r.version = 1U;
    r.sequence = old >= 0 ? records[old].sequence + 1U : 1U;
    r.data = *data;
    r.crc = storage_crc32(&r, offsetof(calibration_record_t, crc));
    r.commit = CAL_COMMIT; r.commit_inverse = (uint32_t)~CAL_COMMIT;
    if (!io->erase(io->context, slot)) { return false; }
    /* Publish the final doubleword only after the payload has read back. */
    for (unsigned offset=0; offset<56U; offset+=8U) {
        uint32_t words[2]; memcpy(words, (const uint8_t *)&r + offset, 8U);
        if (!io->program(io->context, slot, offset, words)) { return false; }
    }
    if (!io->read(io->context, slot, &check) || memcmp(&r, &check, 56U)) { return false; }
    uint32_t commit[2] = {r.commit, r.commit_inverse};
    if (!io->program(io->context, slot, 56U, commit)) { return false; }
    return io->read(io->context, slot, &check) && calibration_record_valid(&check) &&
        !memcmp(&r, &check, sizeof(r));
}
