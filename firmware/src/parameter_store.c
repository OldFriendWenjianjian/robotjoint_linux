#include "parameter_store.h"
#include "storage_crc.h"
#include <stddef.h>
#include <string.h>
#define PARAM_MAGIC 0x50434F46UL /* "FOCP" */
#define PARAM_VERSION 1U
#define PARAM_COMMIT 0x5A3C9617UL
_Static_assert(sizeof(parameter_data_t) == 64U, "Configuration layout");
_Static_assert(sizeof(parameter_record_t) == 96U, "Configuration record layout");
_Static_assert(offsetof(parameter_record_t, commit) % 8U == 0U, "Commit doubleword");

bool parameter_data_valid(const parameter_data_t *d)
{
    if (!d || d->motor<1U || d->motor>4U || d->flags>15U || d->reserved0 || d->reserved1 ||
        !motor_position_hold_config_valid(&d->hold) ||
        !motor_loop_config_valid(&d->loops) ||
        !motor_current_config_fits(&d->current, motor_type_current_max_ma((motor_type_t)d->motor))) {
        return false;
    }
    bool performance=(d->flags&PARAMETER_FLAG_PERFORMANCE)!=0U;
    uint16_t max_speed=motor_type_speed_limit_rpm((motor_type_t)d->motor,performance);
    uint16_t max_voltage=motor_type_voltage_limit_permille((motor_type_t)d->motor,performance);
    if (!d->position_speed || d->position_speed>max_speed ||
        d->voltage_limit<MOTOR_VOLTAGE_LIMIT_MIN_PERMILLE || d->voltage_limit>max_voltage ||
        d->start_modulation<MOTOR_SPEED_START_MOD_MIN_PERMILLE ||
        d->start_modulation>MOTOR_SPEED_START_MOD_MAX_PERMILLE ||
        d->position_min>=d->position_max ||
        d->position_min < -MOTOR_POSITION_TARGET_LIMIT_COUNTS ||
        d->position_max > MOTOR_POSITION_TARGET_LIMIT_COUNTS) { return false; }
    /* Keep zero inside saved limits so an explicitly re-established origin
     * is usable. Restored coordinates still pass the runtime limit guards. */
    return !(d->flags&PARAMETER_FLAG_LIMITS) || (d->position_min<=0 && d->position_max>=0);
}
bool parameter_record_valid(const parameter_record_t *r)
{
    return r && r->magic==PARAM_MAGIC && r->version==PARAM_VERSION && !r->reserved &&
        !r->padding && r->commit==PARAM_COMMIT && r->commit_inverse==(uint32_t)~PARAM_COMMIT &&
        r->crc==storage_crc32(r,offsetof(parameter_record_t,crc)) &&
        parameter_data_valid(&r->data);
}
static int newest(const parameter_io_t *io, parameter_record_t r[2])
{
    bool a=io->read(io->context,0,&r[0]) && parameter_record_valid(&r[0]);
    bool b=io->read(io->context,1,&r[1]) && parameter_record_valid(&r[1]);
    if (!a) { return b?1:-1; }
    if (!b) { return 0; }
    uint32_t delta=r[1].sequence-r[0].sequence;
    return delta && delta<0x80000000UL?1:0;
}
bool parameter_store_read(const parameter_io_t *io, parameter_record_t *r)
{
    parameter_record_t records[2];
    int slot=newest(io,records);
    if (slot<0) { return false; }
    *r=records[slot]; return true;
}
bool parameter_store_write(const parameter_io_t *io, const parameter_data_t *data)
{
    if (!parameter_data_valid(data)) { return false; }
    parameter_record_t records[2],r={0},check;
    int old=newest(io,records);
    if (old>=0 && !memcmp(&records[old].data,data,sizeof(*data))) { return true; }
    unsigned slot=old==0?1U:0U;
    r.magic=PARAM_MAGIC; r.version=PARAM_VERSION;
    r.sequence=old>=0?records[old].sequence+1U:1U;
    r.data=*data; r.crc=storage_crc32(&r,offsetof(parameter_record_t,crc));
    r.commit=PARAM_COMMIT; r.commit_inverse=(uint32_t)~PARAM_COMMIT;
    if (!io->erase(io->context,slot)) { return false; }
    /* Publish the commit doubleword only after the payload has read back. */
    for (unsigned offset=0;offset<offsetof(parameter_record_t,commit);offset+=8U) {
        uint32_t words[2]; memcpy(words,(const uint8_t *)&r+offset,8U);
        if (!io->program(io->context,slot,offset,words)) { return false; }
    }
    if (!io->read(io->context,slot,&check) || memcmp(&r,&check,offsetof(parameter_record_t,commit))) { return false; }
    uint32_t commit[2]={r.commit,r.commit_inverse};
    if (!io->program(io->context,slot,offsetof(parameter_record_t,commit),commit)) { return false; }
    return io->read(io->context,slot,&check) && parameter_record_valid(&check) &&
        !memcmp(&r,&check,sizeof(r));
}
