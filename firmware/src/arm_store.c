#include "arm_store.h"
#include "storage_crc.h"
#include <stddef.h>
#include <string.h>
#define ARM_MAGIC 0x41434F46UL /* "FOCA" */
#define ARM_VERSION 1U
#define ARM_COMMIT 0x6B1D4E29UL
_Static_assert(sizeof(arm_set_t) == 64U, "arm set layout");
_Static_assert(sizeof(arm_store_data_t) == 560U, "arm store layout");
_Static_assert(sizeof(arm_record_t) == 592U, "arm record layout");
_Static_assert(sizeof(arm_record_t) <= 2048U, "arm record fits one page");
_Static_assert(offsetof(arm_record_t, commit) % 8U == 0U, "commit doubleword");

bool arm_record_valid(const arm_record_t *r)
{
    return r && r->magic == ARM_MAGIC && r->version == ARM_VERSION && !r->reserved &&
        !r->padding && r->commit == ARM_COMMIT && r->commit_inverse == (uint32_t)~ARM_COMMIT &&
        r->crc == storage_crc32(r, offsetof(arm_record_t, crc)) &&
        joint_arm_store_data_valid(&r->data);
}
static int newest(const arm_io_t *io, arm_record_t r[2])
{
    bool a = io->read(io->context, 0, &r[0]) && arm_record_valid(&r[0]);
    bool b = io->read(io->context, 1, &r[1]) && arm_record_valid(&r[1]);
    if (!a) { return b ? 1 : -1; }
    if (!b) { return 0; }
    uint32_t delta = r[1].sequence - r[0].sequence;
    return delta && delta < 0x80000000UL ? 1 : 0;
}
bool arm_store_read(const arm_io_t *io, arm_record_t *r)
{
    arm_record_t records[2];
    int slot = newest(io, records);
    if (slot < 0) { return false; }
    *r = records[slot];
    return true;
}
bool arm_store_write(const arm_io_t *io, const arm_store_data_t *data)
{
    static arm_record_t records[2], r, check; /* 1.8 KiB: keep it off the stack */
    if (!joint_arm_store_data_valid(data)) { return false; }
    int old = newest(io, records);
    if (old >= 0 && !memcmp(&records[old].data, data, sizeof(*data))) { return true; }
    unsigned slot = old == 0 ? 1U : 0U;
    memset(&r, 0, sizeof(r));
    r.magic = ARM_MAGIC; r.version = ARM_VERSION;
    r.sequence = old >= 0 ? records[old].sequence + 1U : 1U;
    r.data = *data;
    r.crc = storage_crc32(&r, offsetof(arm_record_t, crc));
    r.commit = ARM_COMMIT; r.commit_inverse = (uint32_t)~ARM_COMMIT;
    if (!io->erase(io->context, slot)) { return false; }
    for (unsigned offset = 0; offset < offsetof(arm_record_t, commit); offset += 8U) {
        uint32_t words[2];
        memcpy(words, (const uint8_t *)&r + offset, 8U);
        if (!io->program(io->context, slot, offset, words)) { return false; }
    }
    if (!io->read(io->context, slot, &check) || memcmp(&r, &check, offsetof(arm_record_t, commit))) { return false; }
    uint32_t commit[2] = {r.commit, r.commit_inverse};
    if (!io->program(io->context, slot, offsetof(arm_record_t, commit), commit)) { return false; }
    return io->read(io->context, slot, &check) && arm_record_valid(&check) && !memcmp(&r, &check, sizeof(r));
}
