#ifndef POSITION_STORE_H
#define POSITION_STORE_H
#include <stdbool.h>
#include <stdint.h>

#define POSITION_RECORDS_PER_PAGE 32U
#define POSITION_FLAG_DIRTY 1U
typedef struct {
    uint32_t magic, sequence;
    int64_t counts;
    uint32_t uid[3];
    uint16_t raw;
    uint8_t motor;
    int8_t direction;
    uint32_t flags, reserved[4], crc, commit, commit_inverse;
} position_record_t;
typedef struct {
    void *context;
    bool (*read)(void *, unsigned page, unsigned index, position_record_t *);
    bool (*erase)(void *, unsigned page);
    bool (*program)(void *, unsigned page, unsigned offset, const uint32_t *);
} position_io_t;
typedef struct {
    const position_io_t *io;
    position_record_t latest;
    unsigned page, next;
    bool present, valid, busy;
} position_store_t;
void position_store_scan(position_store_t *, const position_io_t *);
bool position_record_valid(const position_record_t *);
/* Foreground only, with PWM off. Leaves space for a DIRTY marker and an
 * emergency checkpoint. The previous page remains intact until commit. */
bool position_store_prepare(position_store_t *);
/* Append only: no erase or scan, including when called on power loss. */
bool position_store_append(position_store_t *, const position_record_t *);
bool position_store_restore(const position_record_t *, const uint32_t uid[3],
                            uint8_t motor, int direction, uint16_t raw, int64_t *);
const position_io_t *position_flash_io(void);
bool position_flash_idle(void);
#endif
