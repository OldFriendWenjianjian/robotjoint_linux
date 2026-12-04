#ifndef ARM_STORE_H
#define ARM_STORE_H
/* Swing-arm calibration and learned models, bank-2 pages 114..115
 * (flash_layout.h): two slots, newest valid sequence wins, CRC + commit word. */
#include <stdbool.h>
#include <stdint.h>
#include "joint_arm.h"

typedef struct {
    uint32_t magic, version, sequence, reserved;
    arm_store_data_t data;
    uint32_t crc, padding, commit, commit_inverse;
} arm_record_t;
typedef struct {
    void *context;
    bool (*read)(void *, unsigned, arm_record_t *);
    bool (*erase)(void *, unsigned);
    bool (*program)(void *, unsigned, unsigned, const uint32_t *);
} arm_io_t;
bool arm_record_valid(const arm_record_t *r);
bool arm_store_read(const arm_io_t *io, arm_record_t *r);
bool arm_store_write(const arm_io_t *io, const arm_store_data_t *data);
const arm_io_t *arm_flash_io(void);
#endif
