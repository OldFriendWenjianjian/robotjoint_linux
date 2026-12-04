#include "position_store.h"
#include "storage_crc.h"
#include <stddef.h>
#include <string.h>
#include <limits.h>
#define POSITION_MAGIC 0x58434F46UL /* "FOCX" */
#define POSITION_COMMIT 0x15EC396AUL
_Static_assert(sizeof(position_record_t)==64U, "Position record layout");
_Static_assert(offsetof(position_record_t,commit)==56U, "Position commit offset");
bool position_record_valid(const position_record_t *r)
{
    return r && r->magic==POSITION_MAGIC && r->raw<16384U &&
        r->motor>=1U && r->motor<=4U && (r->direction==1 || r->direction==-1) &&
        r->flags<=POSITION_FLAG_DIRTY && !r->reserved[0] && !r->reserved[1] && !r->reserved[2] && !r->reserved[3] &&
        r->commit==POSITION_COMMIT && r->commit_inverse==(uint32_t)~POSITION_COMMIT &&
        r->crc==storage_crc32(r,offsetof(position_record_t,crc));
}
static bool newer(uint32_t a, uint32_t b)
{ uint32_t delta=a-b; return delta && delta<0x80000000UL; }
static bool erased(const position_record_t *r)
{
    const uint8_t *p=(const uint8_t *)r;
    for (unsigned i=0;i<sizeof(*r);++i) { if (p[i]!=0xFFU) { return false; } }
    return true;
}
void position_store_scan(position_store_t *s, const position_io_t *io)
{
    *s=(position_store_t){.io=io};
    unsigned used[2]={0,0};
    bool damaged[2]={false,false};
    uint32_t last_good[2]={0,0};
    bool have_good[2]={false,false};
    for (unsigned page=0;page<2U;++page) {
        for (unsigned i=0;i<POSITION_RECORDS_PER_PAGE;++i) {
            position_record_t r;
            bool read=io->read(io->context,page,i,&r);
            if (read && erased(&r)) { continue; }
            used[page]=i+1U;
            if (!read || !position_record_valid(&r)) { damaged[page]=true; continue; }
            /* A later committed checkpoint supersedes a torn earlier write. */
            damaged[page]=false; last_good[page]=r.sequence; have_good[page]=true;
            if (!s->present || newer(r.sequence,s->latest.sequence)) {
                s->latest=r; s->page=page; s->present=true;
            }
        }
    }
    s->valid=s->present;
    if (s->present) {
        /* A torn tail on the current page must never expose an older angle.
         * A failed page transfer leaves the intact source authoritative. */
        s->valid=!damaged[s->page];
        s->next=used[s->page];
        unsigned other=1U-s->page;
        if (damaged[other] && (!have_good[other] || newer(last_good[other],s->latest.sequence))) {
            /* First transfer record may be torn. No motion can start before
             * its successful commit, so the original clean record is safe. */
            s->valid=s->valid && !(s->latest.flags&POSITION_FLAG_DIRTY);
        }
    } else {
        s->page=0; s->next=used[0];
        s->present=used[0] || used[1];
    }
}
bool position_store_append(position_store_t *s, const position_record_t *data)
{
    if (s->busy || s->next>=POSITION_RECORDS_PER_PAGE) { return false; }
    s->busy=true;
    position_record_t r=*data, check;
    r.magic=POSITION_MAGIC;
    r.sequence=s->present?s->latest.sequence+1U:1U;
    memset(r.reserved,0,sizeof(r.reserved));
    r.crc=storage_crc32(&r,offsetof(position_record_t,crc));
    r.commit=POSITION_COMMIT; r.commit_inverse=(uint32_t)~POSITION_COMMIT;
    if (!position_record_valid(&r)) { s->busy=false; return false; }
    unsigned index=s->next++;
    bool ok=true;
    for (unsigned offset=0;offset<sizeof(r);offset+=8U) {
        uint32_t words[2]; memcpy(words,(const uint8_t *)&r+offset,8U);
        if (!s->io->program(s->io->context,s->page,index*sizeof(r)+offset,words)) { ok=false; break; }
    }
    if (ok) { ok=s->io->read(s->io->context,s->page,index,&check) &&
        position_record_valid(&check) && !memcmp(&r,&check,sizeof(r)); }
    if (ok) { s->latest=r; s->present=true; s->valid=true; }
    else { s->valid=false; }
    s->busy=false;
    return ok;
}
bool position_store_prepare(position_store_t *s)
{
    if (s->busy) { return false; }
    if (s->next<=POSITION_RECORDS_PER_PAGE-3U) { return true; }
    unsigned old=s->page, old_next=s->next;
    s->busy=true;
    unsigned target=1U-old;
    bool ok=s->io->erase(s->io->context,target);
    s->busy=false;
    if (!ok) { return false; }
    s->page=target; s->next=0;
    if (s->present && position_record_valid(&s->latest)) {
        position_record_t copy=s->latest;
        /* Never turn an uncertain journal into an apparently clean angle. */
        if (!s->valid) { copy.flags=POSITION_FLAG_DIRTY; }
        if (!position_store_append(s,&copy)) { s->page=old; s->next=old_next; return false; }
    }
    return true;
}
bool position_store_restore(const position_record_t *r, const uint32_t uid[3],
                            uint8_t motor, int direction, uint16_t raw, int64_t *out)
{
    if (!position_record_valid(r) || r->flags || memcmp(r->uid,uid,sizeof(r->uid)) ||
        r->motor!=motor || r->direction!=direction || raw>=16384U) { return false; }
    int delta=(int)raw-r->raw;
    if (delta>8192) { delta-=16384; }
    if (delta< -8192) { delta+=16384; }
    /* A half-turn or larger change violates the stationary-off contract. */
    if (delta==8192 || delta==-8192) { return false; }
    int64_t directed=(int64_t)delta*direction;
    if ((directed>0 && r->counts>INT64_MAX-directed) ||
        (directed<0 && r->counts<INT64_MIN-directed)) { return false; }
    *out=r->counts+directed;
    return true;
}
